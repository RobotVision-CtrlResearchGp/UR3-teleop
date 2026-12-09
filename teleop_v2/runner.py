"""Offline end-to-end self-test, read-only shadow runner, and the operator-gated hardware entrypoint."""

from __future__ import annotations

from datetime import datetime
import json
import math
from pathlib import Path
import select
import signal
import sys
import threading
import time
from typing import Any, Callable, Sequence

import numpy as np

from .backends import (
    ExistingCameraAdapter,
    FakeArmBackend,
    FakeCameraBackend,
    FakeGripperBackend,
    ReadOnlyRosShadowAdapter,
    RobotiqModbusAdapter,
    RtdeArmBackend,
    ShadowSinkBackend,
    verify_hardware_gate,
)
from .cameras import validate_camera_specs
from .runtime_api import PublicationBuffer, RuntimeApi
from .desktop_preview import DesktopPreview, check_desktop_environment
from .config import (
    CalibrationManifest,
    ControlConfig,
    DEFAULT_NOMINAL_URDF,
    MappingConfig,
    NOMINAL_DEMO_JOINTS_RAD,
    TcpOffset,
)
from .control_core import ArmControlBackend, ArmFeedback, ControlState, TeleopControlCore, TouchInput
from .io_workers import AsyncRecorder, CameraHub, GripperButtonPolicy, GripperWorker, UdpStatePublisher
from .kinematics import UR3Kinematics
from .mailbox import LatestMailbox
from .trajectory import FixedRatePacer, SmoothTrajectoryPlanner
from .transforms import PoseSE3, axis_angle_to_rot, finite_six, rot_to_quat_xyzw, rot_to_rotvec

# Centered tabletop ready pose (degrees) for calibrated UR3 CB3 + Robotiq 2F-85:
# TCP = [0, -300, +100] mm, gripper straight down [0, 0, -1], min_sv = 0.131, easy reach to z=0 tabletop.
DEFAULT_READY_JOINTS_DEG: tuple[float, ...] = (67.6, -94.0, 104.6, -100.7, -89.9, -22.1)


def parse_ready_joints_deg(spec: str | Sequence[float]) -> tuple[float, ...]:
    """Parse 6 joint angles in degrees into finite radians."""
    if isinstance(spec, str):
        parts = [p.strip() for p in spec.replace(" ", ",").split(",") if p.strip()]
        if len(parts) != 6:
            raise ValueError(f"ready_joints must contain exactly 6 degree values, got {len(parts)}: {spec!r}")
        vals = [float(p) for p in parts]
    else:
        vals = [float(v) for v in spec]
        if len(vals) != 6:
            raise ValueError(f"ready_joints must contain exactly 6 degree values, got {len(vals)}")
    return tuple(math.radians(v) for v in finite_six(vals, "ready_joints_deg"))


def move_to_ready_pose(
    *,
    arm_backend: ArmControlBackend,
    arm_mailbox: LatestMailbox[ArmFeedback],
    kinematics: UR3Kinematics,
    target_q_rad: Sequence[float],
    max_velocity_rad_s: float = 0.35,
    max_acceleration_rad_s2: float = 1.0,
    max_jerk_rad_s3: float = 4.0,
    stale_s: float = 0.30,
    max_future_skew_s: float = 0.0,
    pos_tol_rad: float = 0.008,
    vel_tol_rad_s: float = 0.015,
    abort_check: Callable[[], str | None] | None = None,
    health_check: Callable[[], str | None] | None = None,
    on_stop_failure: Callable[[str], None] | None = None,
    clock_monotonic: Callable[[], float] = time.monotonic,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> tuple[bool, str]:
    """Smooth, interruptible 125 Hz Ruckig move from actual joints to a verified ready pose.

    Never auto-called; strictly bounded to <= 0.50 rad/s with zero endpoint velocity,
    0.08 rad tracking-gap protection, and guaranteed stop_servo() on completion or abort.
    """
    target_q = finite_six(target_q_rad, "target_q_rad")
    if not kinematics.within_limits(target_q):
        raise ValueError("Target ready joints violate URDF revolute joint limits")
    if not math.isfinite(max_velocity_rad_s) or not 0.0 < float(max_velocity_rad_s) <= 0.50:
        raise ValueError(f"Ready-pose speed must be in (0, 0.50] rad/s, got {max_velocity_rad_s}")

    env0 = arm_mailbox.get_fresh(stale_s, max_future_skew_s=max_future_skew_s)
    if max(abs(v) for v in env0.value.qd) > 0.05:
        raise RuntimeError("Robot must be stationary (max|qd| <= 0.05 rad/s) before moving to ready pose")

    move_cfg = ControlConfig(
        rate_hz=125.0,
        ik_rate_hz=125.0,
        lookahead_s=0.08,
        gain=300,
        max_velocity_rad_s=float(max_velocity_rad_s),
        max_acceleration_rad_s2=float(max_acceleration_rad_s2),
        max_jerk_rad_s3=float(max_jerk_rad_s3),
        tracking_gap_rad=0.08,
        stale_s=float(stale_s),
        max_future_skew_s=float(max_future_skew_s),
        gripper_enabled=False,
        recording_enabled=False,
    )
    move_cfg.validate()

    q_start = env0.value.q
    max_delta = max(abs(a - b) for a, b in zip(target_q, q_start))
    if max_delta <= pos_tol_rad:
        return True, "already_at_ready_pose"

    planner = SmoothTrajectoryPlanner(q_start, move_cfg)
    pacer = FixedRatePacer(
        move_cfg.period_s,
        move_cfg.max_lateness_s,
        clock_monotonic=clock_monotonic,
        sleep_fn=sleep_fn,
    )
    last_committed = q_start
    deadline_s = clock_monotonic() + max_delta / float(max_velocity_rad_s) + 10.0
    attempted_send = False

    move_exc: BaseException | None = None
    try:
        while True:
            now_m, _ = pacer.wait_next()
            if abort_check is not None:
                abort_reason = abort_check()
                if abort_reason:
                    return False, f"aborted: {abort_reason}"
            if health_check is not None:
                herr = health_check()
                if herr:
                    raise RuntimeError(herr)
            if now_m > deadline_s:
                raise TimeoutError("Timed out reaching ready pose")

            arm_env = arm_mailbox.get_fresh(stale_s, max_future_skew_s=max_future_skew_s)
            q_act = arm_env.value.q
            qd_act = arm_env.value.qd
            scale = arm_env.value.speed_scaling
            if not math.isfinite(scale) or not 0.0 < scale <= 1.0:
                raise RuntimeError(f"Zero or invalid speed scaling during ready-pose move: {scale}")

            max_gap = max(abs(a - c) for a, c in zip(q_act, last_committed))
            if max_gap > move_cfg.tracking_gap_rad:
                raise RuntimeError(
                    f"Tracking gap exceeded {move_cfg.tracking_gap_rad:.3f} rad during ready-pose move: {max_gap:.4f} rad"
                )

            if (
                max(abs(a - t) for a, t in zip(q_act, target_q)) <= pos_tol_rad
                and max(abs(v) for v in qd_act) <= vel_tol_rad_s
                and max(abs(c - t) for c, t in zip(last_committed, target_q)) <= 0.002
            ):
                return True, "reached_ready_pose"

            step = planner.plan_candidate(target_q, speed_scaling=scale)
            attempted_send = True
            ok = arm_backend.send_servo_j(
                step.position,
                max_velocity=move_cfg.max_velocity_rad_s,
                max_acceleration=move_cfg.max_acceleration_rad_s2,
                period_s=move_cfg.period_s,
                lookahead_s=move_cfg.lookahead_s,
                gain=move_cfg.gain,
            )
            if not ok:
                raise RuntimeError("arm_backend.send_servo_j returned False during ready-pose move")
            planner.commit(step)
            last_committed = step.position
    except BaseException as exc:
        move_exc = exc
        raise
    finally:
        if attempted_send:
            stop_error = None
            try:
                if not arm_backend.stop_servo():
                    stop_error = "arm_backend.stop_servo returned False after ready-pose move"
            except BaseException as exc:
                stop_error = f"arm_backend.stop_servo raised after ready-pose move: {type(exc).__name__}: {exc}"
            if stop_error is not None:
                if on_stop_failure is not None:
                    on_stop_failure(stop_error)
                if move_exc is None:
                    raise RuntimeError(stop_error)
                if hasattr(move_exc, "add_note"):
                    move_exc.add_note(stop_error)


def _percentile(values: list[float], pct: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    idx = min(len(ordered) - 1, max(0, int(math.ceil((pct / 100.0) * len(ordered))) - 1))
    return float(ordered[idx])


def run_offline_selftest(
    *,
    output_root: Path,
    target_mode: str = "pose_6d",
    duration_s: float = 2.0,
    slow_usb_delay_s: float = 0.045,
    slow_record_delay_s: float = 0.030,
) -> dict[str, Any]:
    """Run complete offline 125 Hz end-to-end pipeline using fake backends (zero hardware/ROS).

    Exercises:
    - Coupled 6D translation + rotation with non-identity R_align
    - Orientation lock & unlock without jump
    - Clutch disengage & re-anchor without jump
    - Decoupled IK worker + 125 Hz Ruckig servo loop
    - Slow mock USB gripper (45 ms I/O) & slow async recorder (30 ms write) non-blocking servo
    - Background synthetic RGB-D camera sampling
    - Structured evidence written to `.runtime/rewrite-v2/runs/<timestamp>/`
    """
    run_dir = Path(output_root) / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    run_dir.mkdir(parents=True, exist_ok=False)

    # Non-identity Touch -> UR base alignment (90 deg around Z) for realistic offline verification.
    r_align = (
        (0.0, -1.0, 0.0),
        (1.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
    )
    control_cfg = ControlConfig(
        rate_hz=125.0,
        ik_rate_hz=50.0,
        record_hz=10.0,
        max_duration_s=float(duration_s),
        gripper_enabled=True,
        recording_enabled=True,
    )
    control_cfg.validate()
    mapping_cfg = MappingConfig(
        target_mode=target_mode,
        position_scale=0.5,
        joint_scale=0.5,
        r_align=r_align,
        touch_pose_frame_id="/map",
        ur_tcp_frame_id="base",
        touch_pose_units="m",
        alignment_calibrated=False,
        alignment_source="offline_demo_90deg_z_nominal",
    )
    manifest = CalibrationManifest.nominal_default()
    kinematics = UR3Kinematics(
        urdf_path=DEFAULT_NOMINAL_URDF,
        base_frame="base",
        tip_frame="tool0",
        tcp_offset=TcpOffset(),
    )

    arm_mailbox: LatestMailbox[ArmFeedback] = LatestMailbox("arm_feedback", fault_on_regression=True)
    touch_mailbox: LatestMailbox[TouchInput] = LatestMailbox("touch_input", fault_on_regression=True)

    arm_backend = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=0.9)
    gripper_backend = FakeGripperBackend(
        open_position=3,
        closed_position=227,
        initial_position=3,
        ready=True,
        io_delay_s=slow_usb_delay_s,
        crc_recovered_every=15,
    )
    camera_backend = FakeCameraBackend(name="cam0", width=32, height=24, save_depth=True, fps=30.0)

    recorder = AsyncRecorder(
        run_dir,
        maxsize=control_cfg.record_queue_maxsize,
        write_delay_s=slow_record_delay_s,
    )
    core: TeleopControlCore | None = None

    def on_worker_fault(reason: str) -> None:
        if core is not None:
            core.request_fault(reason)

    gripper_worker = GripperWorker(
        gripper_backend,
        poll_hz=control_cfg.gripper_poll_hz,
        on_fault=on_worker_fault,
    )
    camera_hub = CameraHub([camera_backend], on_fault=on_worker_fault)

    core = TeleopControlCore(
        control_config=control_cfg,
        mapping_config=mapping_cfg,
        kinematics=kinematics,
        arm_backend=arm_backend,
        arm_mailbox=arm_mailbox,
        touch_mailbox=touch_mailbox,
        gripper_port=gripper_worker,
        camera_hub=camera_hub,
        recorder=recorder,
    )
    recorder.set_fault_callback(on_worker_fault)

    (run_dir / "config.json").write_text(
        json.dumps(
            {
                "mode": "offline",
                "target_mode": target_mode,
                "control_config": control_cfg.to_dict(),
                "calibration_manifest": manifest.to_dict(),
            },
            indent=2,
        ),
        encoding="utf-8",
    )

    # Start background I/O workers inside try so partial startup failures still clean up.
    cleanup_errors: list[str] = []
    cycle_gaps_s: list[float] = []
    compute_costs_s: list[float] = []
    max_vel = 0.0
    max_acc = 0.0
    max_jerk = 0.0
    max_ik_pos_err_m = 0.0
    max_ik_rot_err_rad = 0.0
    initial_state = core.state
    feeder_stop = threading.Event()
    feeder: threading.Thread | None = None
    try:
        gripper_worker.start()
        camera_hub.start()
        # Wait briefly for initial gripper status and camera frame (off the servo loop).
        wait_deadline = time.monotonic() + 2.0
        while time.monotonic() < wait_deadline:
            snap = gripper_worker.latest_snapshot()
            cam_ref = camera_hub._samplers[0].latest_ref()
            if snap is not None and snap.ready and cam_ref is not None:
                break
            time.sleep(0.01)

        # Publish initial stationary arm feedback and initial Touch sample.
        now_m = time.monotonic()
        now_w = time.time()
        arm_mailbox.put(arm_backend.read_feedback(), source_ts=now_w, recv_monotonic=now_m)
        touch_anchor_pose = PoseSE3.from_touch_pose(
            position=(0.0, 0.0, 0.0),
            quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
            units="m",
            frame_id="/map",
        )
        touch_anchor_joints = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        touch_mailbox.put(
            TouchInput(pose=touch_anchor_pose, joints=touch_anchor_joints),
            source_ts=now_w,
            recv_monotonic=now_m,
        )

        # Explicitly verify controller starts PAUSED before arm().
        initial_state = core.state
        assert initial_state == ControlState.PAUSED, f"Expected startup PAUSED, got {initial_state}"

        core.arm(
            episode_extra_metadata={
                "demo": "offline_end_to_end",
                "cameras": camera_hub.metadata(),
                "calibration_ready_for_hardware": manifest.is_hardware_ready,
            }
        )
        core.ik_worker.start()

        # Run synthetic Touch & arm feedback feeder thread at 125 Hz while servo runs at 125 Hz.
        start_mono = time.monotonic()
        lock_toggled = False
        lock_released = False
        clutch_disengaged = False
        clutch_reengaged = False

        def feed_inputs() -> None:
            nonlocal lock_toggled, lock_released, clutch_disengaged, clutch_reengaged
            while not feeder_stop.is_set():
                t = time.monotonic() - start_mono
                now_m_i = time.monotonic()
                now_w_i = time.time()

                # Smooth coupled translation (up to 35 mm) + rotation (up to 15 deg).
                dx = 0.025 * math.sin(2.0 * math.pi * 0.4 * t)
                dy = 0.020 * math.sin(2.0 * math.pi * 0.3 * t)
                dz = 0.015 * (1.0 - math.cos(2.0 * math.pi * 0.35 * t))
                angle = 0.22 * math.sin(2.0 * math.pi * 0.35 * t)
                axis = np.array([0.4, -0.5, 0.77], dtype=np.float64)
                axis /= np.linalg.norm(axis)
                q_xyzw = rot_to_quat_xyzw(axis_angle_to_rot(axis, angle))
                # Alternate quaternion sign to exercise double-cover invariance!
                if int(t * 25) % 2 == 1:
                    q_xyzw = -q_xyzw
                touch_pose = PoseSE3.from_touch_pose(
                    position=(dx, dy, dz),
                    quaternion_xyzw=tuple(float(v) for v in q_xyzw),
                    units="m",
                    frame_id="/map",
                )
                touch_joints = tuple(0.08 * math.sin(2.0 * math.pi * 0.3 * t + i * 0.4) for i in range(6))
                touch_mailbox.put(
                    TouchInput(pose=touch_pose, joints=touch_joints),
                    source_ts=now_w_i,
                    recv_monotonic=now_m_i,
                )
                arm_mailbox.put(
                    arm_backend.read_feedback(),
                    source_ts=now_w_i,
                    recv_monotonic=now_m_i,
                )

                # Exercise gripper latest-command slot rapidly (must never block servo or queue backlog).
                grip_target = 3 + int(110 * (0.5 + 0.5 * math.sin(2.0 * math.pi * 0.8 * t)))
                gripper_worker.submit_target(grip_target)

                # Exercise orientation lock/unlock and clutch/reanchor seamlessly mid-run.
                if target_mode == "pose_6d" and core.state == ControlState.ARMED:
                    try:
                        if not lock_toggled and t >= duration_s * 0.25:
                            core.set_orientation_lock(True)
                            lock_toggled = True
                        elif not lock_released and t >= duration_s * 0.45:
                            core.set_orientation_lock(False)
                            lock_released = True
                        elif not clutch_disengaged and t >= duration_s * 0.60:
                            core.disengage_clutch()
                            clutch_disengaged = True
                        elif not clutch_reengaged and t >= duration_s * 0.75:
                            core.reanchor(use_measured_robot=False)
                            clutch_reengaged = True
                    except RuntimeError:
                        # Controller may have transitioned out of ARMED concurrently.
                        pass

                time.sleep(0.004)

        feeder = threading.Thread(target=feed_inputs, name="teleop_v2_offline_feeder", daemon=True)
        feeder.start()

        prev_acc = (0.0,) * 6

        while core.state == ControlState.ARMED:
            report = core.step_once(use_pacer=True)
            if report.committed:
                if report.cycle_gap_s is not None:
                    cycle_gaps_s.append(report.cycle_gap_s)
                compute_costs_s.append(report.compute_s)
                if report.planned_v is not None and report.planned_a is not None:
                    max_vel = max(max_vel, max(abs(v) for v in report.planned_v))
                    max_acc = max(max_acc, max(abs(a) for a in report.planned_a))
                    jerk = tuple((a - pa) / control_cfg.period_s for a, pa in zip(report.planned_a, prev_acc))
                    max_jerk = max(max_jerk, max(abs(j) for j in jerk))
                    prev_acc = report.planned_a
                goal_env = core.goal_mailbox.peek()
                if goal_env is not None and goal_env.value.ik_result is not None:
                    max_ik_pos_err_m = max(max_ik_pos_err_m, goal_env.value.ik_result.pos_error_m)
                    max_ik_rot_err_rad = max(max_ik_rot_err_rad, goal_env.value.ik_result.rot_error_rad)
    finally:
        feeder_stop.set()
        if feeder is not None:
            feeder.join(timeout=2.0)
            if feeder.is_alive():
                cleanup_errors.append("offline_feeder thread did not exit within 2.0s")
        if core.state == ControlState.ARMED:
            try:
                core.request_pause("offline_selftest_complete")
            except Exception as exc:
                cleanup_errors.append(f"core.request_pause: {type(exc).__name__}: {exc}")
        for label, fn in (
            ("ik_worker.stop", core.ik_worker.stop),
            ("gripper_worker.stop", gripper_worker.stop),
            ("camera_hub.stop", camera_hub.stop),
            ("recorder.close", recorder.close),
        ):
            try:
                fn()
            except Exception as exc:
                cleanup_errors.append(f"{label}: {type(exc).__name__}: {exc}")

    # Verify Ruckig generator envelope was strictly respected.
    limits_ok = (
        max_vel <= control_cfg.max_velocity_rad_s + 1e-7
        and max_acc <= control_cfg.max_acceleration_rad_s2 + 1e-7
        and max_jerk <= control_cfg.max_jerk_rad_s3 + 1e-6
    )
    rec_stats = recorder.stats()
    summary = {
        "mode": "offline",
        "target_mode": target_mode,
        "output_dir": str(run_dir),
        "initial_state": initial_state.value,
        "final_state": core.state.value,
        "final_pause_reason": core.pause_reason,
        "fault_reason": core.fault_reason,
        "stop_unconfirmed": core.stop_unconfirmed,
        "stop_errors": list(core.stop_errors),
        "recorder_health_error": recorder.check_health(),
        "cleanup_errors": cleanup_errors,
        "committed_ticks": core.committed_ticks,
        "recorded_frames": recorder.flushed_records,
        "recording_counts": rec_stats,
        "servo_compute_s": {
            "mean": sum(compute_costs_s) / len(compute_costs_s) if compute_costs_s else 0.0,
            "p95": _percentile(compute_costs_s, 95.0),
            "max": max(compute_costs_s, default=0.0),
        },
        "cycle_gap_s": {
            "mean": sum(cycle_gaps_s) / len(cycle_gaps_s) if cycle_gaps_s else 0.0,
            "p95": _percentile(cycle_gaps_s, 95.0),
            "max": max(cycle_gaps_s, default=0.0),
        },
        "trajectory_maxima": {
            "velocity_rad_s": max_vel,
            "acceleration_rad_s2": max_acc,
            "jerk_rad_s3": max_jerk,
            "limits_verified": limits_ok,
        },
        "ik_max_residual": {
            "pos_err_m": max_ik_pos_err_m,
            "rot_err_rad": max_ik_rot_err_rad,
        },
        "slow_io_isolation": {
            "injected_usb_delay_s": slow_usb_delay_s,
            "injected_record_delay_s": slow_record_delay_s,
            "servo_max_compute_s": max(compute_costs_s, default=0.0),
            "gripper_stats": gripper_worker.stats(),
            "gripper_activate_calls": gripper_backend.activate_calls,
            "gripper_usb_comm_stats": dict(gripper_backend.communication_stats),
        },
        "physical_hardware_connected": False,
        "calibration_hardware_ready": manifest.is_hardware_ready,
    }
    try:
        (run_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    except OSError as exc:
        msg = f"summary.json write failed: {type(exc).__name__}: {exc}"
        cleanup_errors.append(msg)
        print(f"ERROR: {msg}", file=sys.stderr, flush=True)
    return summary


def run_shadow_mode(
    *,
    output_root: Path,
    target_mode: str = "pose_6d",
    duration_s: float = 10.0,
    calibration_path: Path | None = None,
    max_future_skew_s: float = 0.0,
    position_scale: float = 1.0,
    ballistic_scaling: bool = False,
    min_position_scale: float = 0.45,
    max_position_scale: float = 2.0,
    ballistic_low_speed_m_s: float = 0.025,
    ballistic_high_speed_m_s: float = 0.20,
    ballistic_z_linear_scale: float | None = 1.5,
    max_velocity_rad_s: float = 0.1,
    max_acceleration_rad_s2: float = 0.3,
    max_jerk_rad_s3: float = 1.0,
) -> dict[str, Any]:
    """Read-only ROS 2 shadow mode: subscribes to Touch + UR3 topics, never connects to UR control."""
    manifest = (
        CalibrationManifest.from_json_file(calibration_path)
        if calibration_path is not None
        else CalibrationManifest.nominal_default()
    )
    run_dir = Path(output_root) / ("shadow-" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    run_dir.mkdir(parents=True, exist_ok=False)

    control_cfg = ControlConfig(
        rate_hz=125.0,
        ik_rate_hz=50.0,
        record_hz=10.0,
        max_velocity_rad_s=float(max_velocity_rad_s),
        max_acceleration_rad_s2=float(max_acceleration_rad_s2),
        max_jerk_rad_s3=float(max_jerk_rad_s3),
        max_future_skew_s=float(max_future_skew_s),
        max_duration_s=float(duration_s),
        gripper_enabled=False,
        recording_enabled=True,
    )
    control_cfg.validate()
    mapping_cfg = manifest.build_mapping_config(
        target_mode=target_mode,
        position_scale=float(position_scale),
        ballistic_scaling=bool(ballistic_scaling),
        min_position_scale=float(min_position_scale),
        max_position_scale=float(max_position_scale),
        ballistic_low_speed_m_s=float(ballistic_low_speed_m_s),
        ballistic_high_speed_m_s=float(ballistic_high_speed_m_s),
        ballistic_z_linear_scale=float(ballistic_z_linear_scale) if (ballistic_scaling and ballistic_z_linear_scale is not None) else None,
    )
    kinematics = manifest.build_kinematics(base_frame="base", tip_frame="tool0")
    (run_dir / "config.json").write_text(
        json.dumps(
            {
                "mode": "shadow",
                "target_mode": target_mode,
                "control_config": control_cfg.to_dict(),
                "calibration_manifest": manifest.to_dict(),
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    arm_mailbox: LatestMailbox[ArmFeedback] = LatestMailbox(
        "ros_arm_feedback",
        fault_on_regression=True,
        max_future_skew_s=control_cfg.max_future_skew_s,
    )
    touch_mailbox: LatestMailbox[TouchInput] = LatestMailbox(
        "ros_touch_input",
        fault_on_regression=True,
        max_future_skew_s=control_cfg.max_future_skew_s,
    )
    # Shadow mode uses a no-op sink backend that NEVER connects to robot hardware.
    shadow_backend = ShadowSinkBackend()
    recorder = AsyncRecorder(run_dir, maxsize=control_cfg.record_queue_maxsize)
    core = TeleopControlCore(
        control_config=control_cfg,
        mapping_config=mapping_cfg,
        kinematics=kinematics,
        arm_backend=shadow_backend,
        arm_mailbox=arm_mailbox,
        touch_mailbox=touch_mailbox,
        recorder=recorder,
        enforce_tracking_gap=False,
    )
    recorder.set_fault_callback(core.request_fault)
    ros_adapter = ReadOnlyRosShadowAdapter(
        mapping_config=mapping_cfg,
        arm_mailbox=arm_mailbox,
        touch_mailbox=touch_mailbox,
        tcp_stale_s=control_cfg.stale_s,
        max_future_skew_s=control_cfg.max_future_skew_s,
    )

    cleanup_errors: list[str] = []
    cycle_gaps_s: list[float] = []
    compute_costs_s: list[float] = []
    armed = False
    try:
        ros_adapter.start()
        print(
            "READ-ONLY SHADOW MODE: zero robot control connections. "
            "Press r + Enter to establish neutral and record candidates, q to exit:",
            flush=True,
        )
        if input().strip() == "r":
            ep_meta = core.arm(episode_extra_metadata={"mode": "shadow", "calibration_manifest": manifest.to_dict()})
            armed = True
            core.ik_worker.start()
            anchor_pose = None
            if target_mode == "pose_6d":
                arm_env0 = arm_mailbox.peek()
                if arm_env0 is not None:
                    anchor_pose = kinematics.fk(arm_env0.value.q)
            print(
                f"SHADOW ARMED ({target_mode}, pos_scale={position_scale}, max_v={max_velocity_rad_s} rad/s, "
                f"duration={duration_s}s) — move Touch to inspect candidate 6D targets; s + Enter or Ctrl+C to stop.",
                flush=True,
            )

            last_status = 0.0
            while core.state == ControlState.ARMED:
                report = core.step_once(use_pacer=True)
                if report.committed:
                    if report.cycle_gap_s is not None:
                        cycle_gaps_s.append(report.cycle_gap_s)
                    compute_costs_s.append(report.compute_s)
                now_m = time.monotonic()
                if now_m - last_status >= 0.5:
                    last_status = now_m
                    goal_env = core.goal_mailbox.peek()
                    if goal_env is not None and goal_env.value.target_pose is not None and anchor_pose is not None:
                        tp = goal_env.value.target_pose
                        dp = tp.position_vec - anchor_pose.position_vec
                        rv = rot_to_rotvec(tp.rotation_matrix @ anchor_pose.rotation_matrix.T)
                        ik_res = goal_env.value.ik_result
                        if ik_res is None:
                            ik_st = "n/a"
                        elif not ik_res.converged:
                            ik_st = f"HOLD({ik_res.status.value})"
                        else:
                            ik_st = ik_res.status.value
                        print(
                            f"  [shadow] Δpos(mm)=[{dp[0]*1000:+6.1f}, {dp[1]*1000:+6.1f}, {dp[2]*1000:+6.1f}] "
                            f"Δrot(deg)=[{math.degrees(rv[0]):+5.1f}, {math.degrees(rv[1]):+5.1f}, {math.degrees(rv[2]):+5.1f}] "
                            f"k={core.ik_worker.effective_position_scale:.2f} IK={ik_st} ticks={core.committed_ticks}",
                            flush=True,
                        )
                try:
                    ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                except (OSError, ValueError):
                    ready = []
                if ready:
                    line = sys.stdin.readline()
                    if line == "":
                        core.request_pause("shadow_stdin_eof")
                        break
                    cmd = line.strip().lower()
                    if cmd in ("s", "q"):
                        core.request_pause(f"shadow_operator_{cmd}")
                        break
                    elif cmd == "l" and target_mode == "pose_6d":
                        locked = not core.ik_worker.orientation_locked
                        core.set_orientation_lock(locked)
                        print(f"  [shadow] orientation_lock -> {locked}", flush=True)
                    elif cmd == "c" and target_mode == "pose_6d":
                        if core.ik_worker.clutch_engaged:
                            core.disengage_clutch()
                            print("  [shadow] clutch DISENGAGED (reposition Touch safely)", flush=True)
                        else:
                            core.reanchor(use_measured_robot=False)
                            print("  [shadow] clutch RE-ENGAGED (zero jump)", flush=True)
    except KeyboardInterrupt:
        core.request_pause("shadow_keyboard_interrupt")
    finally:
        if core.state == ControlState.ARMED:
            try:
                core.request_pause("shadow_exit_cleanup")
            except Exception as exc:
                cleanup_errors.append(f"core.request_pause: {type(exc).__name__}: {exc}")
        for label, fn in (
            ("ik_worker.stop", core.ik_worker.stop),
            ("ros_adapter.close", ros_adapter.close),
            ("recorder.close", recorder.close),
        ):
            try:
                fn()
            except Exception as exc:
                cleanup_errors.append(f"{label}: {type(exc).__name__}: {exc}")

    rec_stats = recorder.stats()
    summary = {
        "mode": "shadow",
        "target_mode": target_mode,
        "output_dir": str(run_dir),
        "armed": armed,
        "final_state": core.state.value,
        "final_pause_reason": core.pause_reason,
        "fault_reason": core.fault_reason,
        "stop_unconfirmed": core.stop_unconfirmed,
        "stop_errors": list(core.stop_errors),
        "recorder_health_error": recorder.check_health(),
        "cleanup_errors": cleanup_errors,
        "committed_ticks": core.committed_ticks,
        "recorded_frames": recorder.flushed_records,
        "recording_counts": rec_stats,
        "servo_compute_s": {
            "mean": sum(compute_costs_s) / len(compute_costs_s) if compute_costs_s else 0.0,
            "p95": _percentile(compute_costs_s, 95.0),
            "max": max(compute_costs_s, default=0.0),
        },
        "cycle_gap_s": {
            "mean": sum(cycle_gaps_s) / len(cycle_gaps_s) if cycle_gaps_s else 0.0,
            "p95": _percentile(cycle_gaps_s, 95.0),
            "max": max(cycle_gaps_s, default=0.0),
        },
        "physical_hardware_connected": False,
        "calibration_hardware_ready": manifest.is_hardware_ready,
    }
    try:
        (run_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    except OSError as exc:
        msg = f"summary.json write failed: {type(exc).__name__}: {exc}"
        cleanup_errors.append(msg)
        print(f"ERROR: {msg}", file=sys.stderr, flush=True)
    return summary


def refuse_uncalibrated_hardware_cli(calibration_path: Path | None) -> None:
    """Enforce calibration & TTY gates for --mode hardware; fail loudly if unready."""
    manifest = (
        CalibrationManifest.from_json_file(calibration_path)
        if calibration_path is not None
        else CalibrationManifest.nominal_default()
    )
    verify_hardware_gate(manifest, is_tty=sys.stdin.isatty())
    raise RuntimeError(
        "Use `python teleop_v2.py --mode hardware` with a verified calibration manifest on the operator TTY "
        "(run_hardware_mode); this legacy guard function never starts hardware."
    )


# Backward-compatible alias for existing tests/scripts.
run_offline_demo = run_offline_selftest


def run_hardware_mode(
    *,
    output_root: Path,
    calibration_path: Path | None,
    host: str = "192.168.1.120",
    target_mode: str = "pose_6d",
    duration_s: float = 15.0,
    position_scale: float = 0.5,
    ballistic_scaling: bool = False,
    min_position_scale: float = 0.6,
    max_position_scale: float = 2.5,
    ballistic_low_speed_m_s: float = 0.025,
    ballistic_high_speed_m_s: float = 0.14,
    ballistic_z_linear_scale: float | None = 1.5,
    joint_scale: float = 0.5,
    max_velocity_rad_s: float = 0.2,
    max_acceleration_rad_s2: float = 0.6,
    max_jerk_rad_s3: float = 2.0,
    lookahead_s: float = 0.1,
    gain: int = 300,
    watchdog_hz: float = 2.0,
    stop_decel_rad_s2: float = 3.5,
    max_future_skew_s: float = 0.0,
    gripper_port: str | None = None,
    gripper_open_position: int = 3,
    gripper_closed_position: int = 227,
    gripper_speed: int = 30,
    gripper_force: int = 20,
    gripper_mode: str = "hold_force",
    camera_specs: tuple[str, ...] = (),
    save_depth: bool = False,
    record_hz: float = 10.0,
    recording_enabled: bool = True,
    ready_joints_deg: tuple[float, ...] = DEFAULT_READY_JOINTS_DEG,
    require_dual_realsense: bool = False,
    camera_mode: str = "auto",
    api_port: int | None = None,
    state_udp_port: int = 18765,
    capture_on_arm: bool = True,
    local_preview: bool = False,
) -> dict[str, Any]:
    """Calibration- and TTY-gated physical UR3 CB3 125 Hz 6D teleoperation runner.

    Safety invariants:
    - Refuses startup unless interactive TTY + complete CalibrationManifest pass verify_hardware_gate().
    - Never uploads CB3 RTDE script or sends any target until operator explicitly enters 'r'.
    - Refuses to connect if legacy 'teleop_and_record_node' is detected on ROS domain.
    - Never auto-homes, auto-activates gripper, or auto-recovers from FAULT.
    - Single-owner RTDE command serialization: servoJ while ARMED, 10 Hz kick_watchdog only while PAUSED/FAULT.
    - Always stops arm (servoStop + stopScript) BEFORE tearing down auxiliary workers.
    """
    camera_specs = validate_camera_specs(camera_specs, require_dual_realsense=require_dual_realsense, mode=camera_mode)
    if api_port is not None and not 0 <= api_port <= 65535:
        raise ValueError("API port must be 0..65535")
    if not 0 <= int(state_udp_port) <= 65535:
        raise ValueError("state_udp_port must be 0..65535")
    if local_preview:
        if not camera_specs:
            raise ValueError("Local preview requires at least one configured camera")
        check_desktop_environment()
    manifest = (
        CalibrationManifest.from_json_file(calibration_path)
        if calibration_path is not None
        else CalibrationManifest.nominal_default()
    )
    verify_hardware_gate(manifest, is_tty=sys.stdin.isatty())

    control_cfg = ControlConfig(
        rate_hz=125.0,
        ik_rate_hz=125.0,
        record_hz=float(record_hz),
        record_queue_maxsize=max(64, int(math.ceil(float(record_hz) * 6.0))),
        lookahead_s=float(lookahead_s),
        gain=int(gain),
        max_velocity_rad_s=float(max_velocity_rad_s),
        max_acceleration_rad_s2=float(max_acceleration_rad_s2),
        max_jerk_rad_s3=float(max_jerk_rad_s3),
        max_future_skew_s=float(max_future_skew_s),
        max_duration_s=float(duration_s),
        watchdog_hz=float(watchdog_hz),
        gripper_enabled=bool(gripper_port),
        recording_enabled=bool(recording_enabled),
        ik_pos_tol_m=5e-4,
        ik_rot_tol_rad=5e-3,
        ik_max_iters=25,
        hold_on_ik_reject=True,
    )
    control_cfg.validate()
    ready_q_rad = parse_ready_joints_deg(ready_joints_deg)
    mapping_cfg = manifest.build_mapping_config(
        target_mode=target_mode,
        position_scale=float(position_scale),
        joint_scale=float(joint_scale),
        ballistic_scaling=bool(ballistic_scaling),
        min_position_scale=float(min_position_scale),
        max_position_scale=float(max_position_scale),
        ballistic_low_speed_m_s=float(ballistic_low_speed_m_s),
        ballistic_high_speed_m_s=float(ballistic_high_speed_m_s),
        ballistic_z_linear_scale=float(ballistic_z_linear_scale) if (ballistic_scaling and ballistic_z_linear_scale is not None) else None,
    )
    kinematics = manifest.build_kinematics(base_frame="base", tip_frame="tool0")

    scale_desc = (
        f"ballistic_xy[{min_position_scale:.2f}..{max_position_scale:.2f}],z={ballistic_z_linear_scale:.2f}"
        if (ballistic_scaling and ballistic_z_linear_scale is not None)
        else (f"ballistic[{min_position_scale:.2f}..{max_position_scale:.2f}]" if ballistic_scaling else f"{position_scale}")
    )

    run_dir = Path(output_root) / ("hardware-" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    run_dir.mkdir(parents=True, exist_ok=False)
    (run_dir / "config.json").write_text(
        json.dumps(
            {
                "mode": "hardware",
                "host": host,
                "target_mode": target_mode,
                "position_scale": float(position_scale),
                "ballistic_scaling": bool(ballistic_scaling),
                "min_position_scale": float(min_position_scale),
                "max_position_scale": float(max_position_scale),
                "ballistic_low_speed_m_s": float(ballistic_low_speed_m_s),
                "ballistic_high_speed_m_s": float(ballistic_high_speed_m_s),
                "joint_scale": float(joint_scale),
                "stop_decel_rad_s2": float(stop_decel_rad_s2),
                "gripper_port": gripper_port,
                "camera_specs": list(camera_specs),
                "save_depth": bool(save_depth),
                "record_hz": float(record_hz),
                "require_dual_realsense": require_dual_realsense,
                "camera_mode": "single" if len(camera_specs) == 1 else "dual" if len(camera_specs) == 2 else "none" if not camera_specs else "multi",
                "capture_on_arm": capture_on_arm,
                "api_port_requested": api_port,
                "state_udp_port": int(state_udp_port),
                "local_preview": local_preview,
                "control_config": control_cfg.to_dict(),
                "calibration_manifest": manifest.to_dict(),
            },
            indent=2,
        ),
        encoding="utf-8",
    )

    arm_mailbox: LatestMailbox[ArmFeedback] = LatestMailbox(
        "rtde_arm_feedback",
        fault_on_regression=True,
        max_future_skew_s=control_cfg.max_future_skew_s,
    )
    touch_mailbox: LatestMailbox[TouchInput] = LatestMailbox(
        "ros_touch_input",
        fault_on_regression=True,
        max_future_skew_s=control_cfg.max_future_skew_s,
    )

    rtde_backend = RtdeArmBackend(
        host=host,
        config=control_cfg,
        manifest=manifest,
        stop_decel_rad_s2=float(stop_decel_rad_s2),
    )

    core: TeleopControlCore | None = None

    def on_worker_fault(reason: str) -> None:
        if core is not None:
            core.request_fault(reason)

    gripper_adapter: RobotiqModbusAdapter | None = None
    gripper_worker: GripperWorker | None = None
    button_policy: GripperButtonPolicy | None = None
    if gripper_port:
        gripper_adapter = RobotiqModbusAdapter(
            port=gripper_port,
            open_position=int(gripper_open_position),
            closed_position=int(gripper_closed_position),
            speed=int(gripper_speed),
            force=int(gripper_force),
        )
        gripper_worker = GripperWorker(
            gripper_adapter,
            poll_hz=control_cfg.gripper_poll_hz,
            on_fault=on_worker_fault,
        )
        button_policy = GripperButtonPolicy(
            open_position=int(gripper_open_position),
            closed_position=int(gripper_closed_position),
            mode=gripper_mode,
        )

    camera_hub: CameraHub | None = None
    if camera_specs:
        adapters = []
        for idx, spec in enumerate(camera_specs):
            kind, sep, serial = spec.partition(":")
            if not sep or not serial:
                raise ValueError(f"Camera spec must be TYPE:SERIAL (e.g. realsense:922612070843), got {spec!r}")
            adapters.append(
                ExistingCameraAdapter(kind.strip().lower(), f"camera_{idx}", serial.strip(), save_depth=bool(save_depth))
            )
        camera_hub = CameraHub(adapters, on_fault=on_worker_fault)

    recorder: AsyncRecorder | None = (
        AsyncRecorder(run_dir, maxsize=control_cfg.record_queue_maxsize) if recording_enabled else None
    )

    def on_touch_buttons(buttons: tuple[bool, ...], now_mono: float) -> None:
        if core is None or gripper_worker is None or button_policy is None:
            return
        grey = bool(buttons[0]) if len(buttons) > 0 else False
        white = bool(buttons[1]) if len(buttons) > 1 else False
        if core.state != ControlState.ARMED:
            button_policy.sync_idle(grey, white)
            return
        snap = gripper_worker.latest_snapshot()
        if snap is None or not snap.ready:
            button_policy.sync_idle(grey, white)
            return
        target = button_policy.compute_target(
            grey,
            white,
            snap.actual_position,
            now_mono,
            object_status=snap.object_status,
            requested_position=snap.requested_position,
        )
        if target is not None:
            gripper_worker.submit_target(target)

    prearm_arm_mailbox: LatestMailbox[ArmFeedback] = LatestMailbox(
        "prearm_ros_arm_preview",
        fault_on_regression=False,
        max_future_skew_s=control_cfg.max_future_skew_s,
    )
    ros_adapter = ReadOnlyRosShadowAdapter(
        mapping_config=mapping_cfg,
        arm_mailbox=prearm_arm_mailbox,
        touch_mailbox=touch_mailbox,
        on_button_event=on_touch_buttons,
        tcp_stale_s=control_cfg.stale_s,
        max_future_skew_s=control_cfg.max_future_skew_s,
        subscribe_arm=True,
    )

    publication = PublicationBuffer() if api_port is not None or local_preview else None
    state_publisher = UdpStatePublisher("127.0.0.1", int(state_udp_port)) if int(state_udp_port) > 0 else None
    api: RuntimeApi | None = None
    preview: DesktopPreview | None = None
    core = TeleopControlCore(
        control_config=control_cfg,
        mapping_config=mapping_cfg,
        kinematics=kinematics,
        arm_backend=rtde_backend,
        arm_mailbox=arm_mailbox,
        touch_mailbox=touch_mailbox,
        gripper_port=gripper_worker,
        camera_hub=camera_hub,
        recorder=recorder,
        publication=publication,
        state_publisher=state_publisher,
        capture_on_arm=capture_on_arm,
    )
    if recorder is not None:
        recorder.set_fault_callback(on_worker_fault)

    reader_stop = threading.Event()
    reader_thread: threading.Thread | None = None

    def rtde_feedback_loop() -> None:
        while not reader_stop.is_set():
            try:
                fb = rtde_backend.read_feedback(only_if_new=True)
                if fb is not None:
                    arm_mailbox.put(fb, source_ts=time.time(), recv_monotonic=time.monotonic())
            except Exception as exc:
                if not reader_stop.is_set():
                    arm_mailbox.latch_error(f"RTDE feedback error: {exc}")
                    on_worker_fault(f"RTDE feedback error: {exc}")
                return
            time.sleep(0.002)

    signal_stop = threading.Event()
    prev_sigint = signal.getsignal(signal.SIGINT)
    prev_sigterm = signal.getsignal(signal.SIGTERM)

    def _on_signal(signum: int, _frame: Any) -> None:
        signal_stop.set()
        if core is not None and core.state == ControlState.ARMED:
            try:
                core.request_pause(f"signal_{signum}")
            except Exception:
                pass

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    cleanup_errors: list[str] = []
    cycle_gaps_s: list[float] = []
    compute_costs_s: list[float] = []
    episodes_armed = 0
    rtde_connected = False
    dashboard_before: dict[str, str] | None = None

    def ensure_rtde_connected() -> None:
        nonlocal reader_thread, rtde_connected, dashboard_before
        if (
            rtde_connected
            and rtde_backend.is_program_running
            and reader_thread is not None
            and reader_thread.is_alive()
        ):
            return
        if "teleop_and_record_node" in ros_adapter.node_names():
            raise RuntimeError("Legacy teleop_and_record_node is running; stop it before connecting RTDE.")
        # Clean up any stale RTDE connection/reader before reconnecting.
        if rtde_connected or rtde_backend.is_connected or (reader_thread is not None and reader_thread.is_alive()):
            reader_stop.set()
            try:
                rtde_backend.close()
            except Exception:
                pass
            if reader_thread is not None:
                reader_thread.join(timeout=1.5)
                reader_thread = None
            rtde_connected = False
            arm_mailbox.reset()
        # ur_rtde constructors hold the Python GIL for ~0.35-1.5s while connecting/uploading script.
        # Keep GripperWorker stopped during connect() so its 0.20s read budget is never starved!
        if gripper_worker is not None:
            try:
                gripper_worker.stop(timeout_s=1.5)
            except Exception:
                pass
        dashboard_before = rtde_backend.connect(is_tty=True)
        rtde_connected = True
        (run_dir / "dashboard_before_start.json").write_text(
            json.dumps(dashboard_before, indent=2), encoding="utf-8"
        )
        reader_stop.clear()
        reader_thread = threading.Thread(target=rtde_feedback_loop, name="teleop_v2_rtde_reader", daemon=True)
        reader_thread.start()
        rtde_backend.kick_watchdog()
        if gripper_adapter is not None and gripper_worker is not None:
            # Flush one read-only status poll after the >1s idle/RTDE-connect wait so Robotiq's
            # harmless >=1s communication-gap flag (0x09) clears before GripperWorker begins polling.
            try:
                st_warm = gripper_adapter.read_status()
                rtde_backend.kick_watchdog()
                if st_warm.fault == 0x09:
                    time.sleep(0.05)
                    gripper_adapter.read_status()
                    rtde_backend.kick_watchdog()
            except Exception:
                pass
            gripper_worker.clear_error()
            gripper_worker.start()
        deadline = time.monotonic() + 2.0
        last_wait_kick = time.monotonic()
        while time.monotonic() < deadline:
            now_wait = time.monotonic()
            if now_wait - last_wait_kick >= 0.08:
                rtde_backend.kick_watchdog()
                last_wait_kick = now_wait
            arm_ok = arm_mailbox.peek() is not None
            grip_ok = gripper_worker is None or (
                gripper_worker.latest_snapshot() is not None
                and (now_wait - gripper_worker.latest_snapshot().observed_monotonic) < control_cfg.stale_s  # type: ignore[union-attr]
            )
            cam_ok = True
            if camera_hub is not None:
                try:
                    camera_hub.snapshot_refs(control_cfg.stale_s)
                except Exception:
                    cam_ok = False
            if arm_ok and grip_ok and cam_ok:
                rtde_backend.kick_watchdog()
                return
            time.sleep(0.02)
        raise RuntimeError("Timed out waiting for fresh RTDE/gripper/camera samples after RTDE connect")

    def print_readiness() -> None:
        touch_env = touch_mailbox.peek()
        if touch_env is not None and touch_env.value.pose is not None:
            tx, ty, tz = (v * 1000.0 for v in touch_env.value.pose.position_m)
            if abs(tx) < 18.0 and ty > 72.0 and tz < -45.0:
                t_status = "WARN: IN CRADLE/DOCK — lift stylus out & hold near center before pressing r!"
            elif abs(tx) <= 55.0 and -15.0 <= ty <= 65.0 and -20.0 <= tz <= 115.0:
                t_status = "OK (centered in workspace)"
            else:
                t_status = "WARN: near Touch workspace edge — re-center stylus in mid-air before r"
            print(f"  [POSE] Touch(mm)=[{tx:+5.1f},{ty:+5.1f},{tz:+5.1f}] -> {t_status}", flush=True)
        else:
            print("  [POSE] Touch: waiting for /phantom/phantom/pose ...", flush=True)

        q_cur: tuple[float, ...] | None = None
        arm_env = arm_mailbox.peek() or prearm_arm_mailbox.peek()
        if arm_env is not None:
            q_cur = arm_env.value.q
        else:
            try:
                from real.ur3_feedback import FeedbackReader

                with FeedbackReader(host, port=30013, timeout=0.5) as fb_reader:
                    q_cur = tuple(float(v) for v in fb_reader.read().positions)
            except Exception:
                q_cur = None
        if q_cur is not None:
            fk_tcp = kinematics.fk(q_cur, include_tcp=True)
            fk_t0 = kinematics.fk(q_cur, include_tcp=False)
            ux, uy, uz = (v * 1000.0 for v in fk_tcp.position_m)
            r_tcp = math.hypot(ux, uy)
            r_t0 = math.hypot(fk_t0.position_m[0] * 1000.0, fk_t0.position_m[1] * 1000.0)
            elbow_deg = math.degrees(q_cur[2])
            min_sv = float(np.linalg.svd(kinematics.jacobian(q_cur, include_tcp=True), compute_uv=False)[-1])
            if min_sv < 0.025 or abs(elbow_deg) < 30.0:
                u_status = f"WARN: near singularity/straight elbow (elbow={elbow_deg:+.0f}°, min_sv={min_sv:.4f}) — bend elbow 75-110° first!"
            elif r_t0 > 400.0 or r_tcp > 410.0:
                u_status = f"WARN: near 500mm reach edge (r_tcp={r_tcp:.0f}mm, r_wrist={r_t0:.0f}mm) — pull closer to r=260-360mm!"
            else:
                u_status = f"OK (r_tcp={r_tcp:.0f}mm, elbow={elbow_deg:+.0f}°, min_sv={min_sv:.4f})"
            print(f"  [POSE] UR3 TCP(mm)=[{ux:+5.1f},{uy:+5.1f},{uz:+5.1f}] -> {u_status}", flush=True)
        else:
            print("  [POSE] UR3: waiting for feedback (30013 / ROS / RTDE) ...", flush=True)

    def print_menu() -> None:
        grip_tag = f" | gripper={gripper_mode}(f={gripper_force},v={gripper_speed})" if gripper_worker is not None else ""
        udp_tag = f" | state_udp=127.0.0.1:{int(state_udp_port)}" if state_publisher is not None else ""
        print(
            f"\n[teleop_v2 HARDWARE | state={core.state.value} | mode={target_mode} | "
            f"pos_scale={scale_desc} | max_v={max_velocity_rad_s} rad/s | "
            f"max_a={max_acceleration_rad_s2} | max_j={max_jerk_rad_s3} | "
            f"lookahead={lookahead_s}s | gain={gain} | duration={duration_s}s{grip_tag}{udp_tag}]",
            flush=True,
        )
        if core.fault_reason:
            print(f"  FAULT: {core.fault_reason} (stop_unconfirmed={core.stop_unconfirmed})", flush=True)
        print_readiness()
        print(
            "  Commands: g=go to ready pose | r=arm & start | p=refresh pose check | s=pause | l=toggle orient lock | "
            "c=toggle clutch | k=clear/recover fault | q=quit (Ctrl+C safe stop)",
            flush=True,
        )

    try:
        if state_publisher is not None:
            state_publisher.start()
        ros_adapter.start()
        # Start RealSense cameras FIRST and wait for initial frames so USB 3/2 enumeration
        # burst settles before opening the shared-controller FTDI USB gripper serial link.
        if camera_hub is not None:
            camera_hub.start()
            cam_dl = time.monotonic() + 3.0
            while time.monotonic() < cam_dl:
                try:
                    camera_hub.snapshot_refs(1.0)
                    break
                except Exception:
                    time.sleep(0.05)
            time.sleep(0.2)
            print(f"Cameras started: {[s for s in camera_specs]}", flush=True)
        if gripper_adapter is not None and gripper_worker is not None:
            gripper_adapter.connect()
            st0 = gripper_adapter.read_status()
            print(
                f"USB Gripper connected: ready={st0.ready}, "
                f"pos={st0.actual_position}, fault={st0.fault} (polling starts after RTDE connect)",
                flush=True,
            )

        # Give read-only ROS subscriptions a brief moment so initial pose check shows live Touch/UR3 state.
        pose_dl = time.monotonic() + 0.4
        while time.monotonic() < pose_dl:
            if touch_mailbox.peek() is not None and prearm_arm_mailbox.peek() is not None:
                break
            time.sleep(0.02)

        print(
            "HARDWARE MODE READY (PAUSED; CB3 RTDE script NOT uploaded yet). "
            "Confirm workspace is clear & E-stop is within reach.",
            flush=True,
        )
        print_menu()

        def idle_feedback() -> dict[str, Any]:
            env = arm_mailbox.peek() or prearm_arm_mailbox.peek()
            return {} if env is None else dict(record_unix=env.source_ts,
                record_monotonic=env.recv_monotonic, actual_q=list(env.value.q),
                actual_qd=list(env.value.qd), speed_scaling=env.value.speed_scaling)

        if api_port is not None:
            api = RuntimeApi(publication=publication, status=core.session_status,
                cameras=camera_hub, camera_metadata=camera_hub.metadata() if camera_hub else [],
                idle_feedback=idle_feedback, port=api_port, token_file=run_dir/"api-token",
                run_id=run_dir.name, stale_s=control_cfg.stale_s)
            api.start()
            print(f"Local backend: http://127.0.0.1:{api.port}/v1/status; token file: {api.token_file}", flush=True)

        if local_preview:
            preview = DesktopPreview(cameras=camera_hub,status=core.session_status,
                                     feedback=idle_feedback,publication=publication)
            preview.start()
            print("Local camera window opened on server desktop (read-only; close/Esc only closes preview).",flush=True)

        last_kick = 0.0
        last_status = 0.0
        anchor_pose: PoseSE3 | None = None

        while not signal_stop.is_set():
            if api is not None:
                api.process_commands(core)
            if core.state == ControlState.ARMED:
                report = core.step_once(use_pacer=True)
                if report.committed:
                    if report.cycle_gap_s is not None:
                        cycle_gaps_s.append(report.cycle_gap_s)
                    compute_costs_s.append(report.compute_s)
                if core.state != ControlState.ARMED:
                    print(
                        f"\n[teleop_v2] Transitioned to {core.state.value} "
                        f"(pause={core.pause_reason}, fault={core.fault_reason}, "
                        f"stop_unconfirmed={core.stop_unconfirmed})",
                        flush=True,
                    )
                    print_menu()
                    continue

                now_m = time.monotonic()
                if now_m - last_status >= 1.0:
                    last_status = now_m
                    goal_env = core.goal_mailbox.peek()
                    arm_env = arm_mailbox.peek()
                    gap_deg = (
                        math.degrees(max(abs(a - c) for a, c in zip(report.actual_q, report.committed_q)))
                        if (report.actual_q is not None and report.committed_q is not None)
                        else 0.0
                    )
                    if goal_env is not None and goal_env.value.target_pose is not None and anchor_pose is not None:
                        tp = goal_env.value.target_pose
                        dp = tp.position_vec - anchor_pose.position_vec
                        ik_res = goal_env.value.ik_result
                        if ik_res is None:
                            ik_st = "n/a"
                        elif not ik_res.converged:
                            ik_st = f"HOLD({ik_res.status.value})"
                        else:
                            ik_st = ik_res.status.value
                        grip_txt = ""
                        if gripper_worker is not None:
                            gs = gripper_worker.latest_snapshot()
                            if gs is not None:
                                obj_tag = "(OBJ)" if gs.object_status == 2 else ""
                                grip_txt = f" grip={gs.actual_position}{obj_tag}"
                        print(
                            f"  [ARMED] Δpos(mm)=[{dp[0]*1000:+5.1f},{dp[1]*1000:+5.1f},{dp[2]*1000:+5.1f}] "
                            f"k={core.ik_worker.effective_position_scale:.2f} gap={gap_deg:.2f}° IK={ik_st}{grip_txt} "
                            f"lock={core.ik_worker.orientation_locked} clutch={core.ik_worker.clutch_engaged} "
                            f"ticks={core.committed_ticks}",
                            flush=True,
                        )
                    elif arm_env is not None:
                        print(f"  [ARMED] gap={gap_deg:.2f}° ticks={core.committed_ticks}", flush=True)

                try:
                    ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                except (OSError, ValueError):
                    ready = []
                if ready:
                    line = sys.stdin.readline()
                    if line == "":
                        core.request_pause("hardware_stdin_eof")
                        break
                    cmd = line.strip().lower()
                    if cmd == "s":
                        core.request_pause("operator_s")
                        print_menu()
                    elif cmd == "q":
                        core.request_pause("operator_q")
                        break
                    elif cmd == "l" and target_mode == "pose_6d":
                        locked = not core.ik_worker.orientation_locked
                        core.set_orientation_lock(locked)
                        print(f"  [ARMED] orientation_lock -> {locked}", flush=True)
                    elif cmd == "c" and target_mode == "pose_6d":
                        if core.ik_worker.clutch_engaged:
                            core.disengage_clutch()
                            print("  [ARMED] clutch DISENGAGED — reposition Touch, then press c + Enter to re-engage", flush=True)
                        else:
                            core.reanchor(use_measured_robot=False)
                            print("  [ARMED] clutch RE-ENGAGED (zero jump)", flush=True)
            else:
                # Idle (PAUSED or FAULT): keep CB3 watchdog alive at 10 Hz if RTDE script is connected.
                now_m = time.monotonic()
                if rtde_backend.is_connected and (now_m - last_kick >= 0.1):
                    last_kick = now_m
                    try:
                        rtde_backend.kick_watchdog()
                    except Exception as exc:
                        print(f"  [WARN] idle kick_watchdog failed: {exc}", flush=True)
                        core.request_fault(f"idle watchdog kick failed: {exc}")

                try:
                    ready, _, _ = select.select([sys.stdin], [], [], 0.05)
                except (OSError, ValueError):
                    break
                if not ready:
                    continue
                line = sys.stdin.readline()
                if line == "":
                    break
                cmd = line.strip().lower()
                if cmd == "q":
                    break
                elif cmd == "p":
                    print_readiness()
                elif cmd == "g" or cmd == "g yes":
                    if core.state != ControlState.PAUSED or core.stop_unconfirmed:
                        print(
                            f"  [READY MOVE REFUSED] Must be in PAUSED with stop confirmed "
                            f"(state={core.state.value}, stop_unconfirmed={core.stop_unconfirmed}); press k first.",
                            flush=True,
                        )
                        print_menu()
                        continue
                    ready_fk = kinematics.fk(ready_q_rad, include_tcp=True)
                    r_xyz = [round(v * 1000.0, 1) for v in ready_fk.position_m]
                    r_deg = [round(math.degrees(v), 1) for v in ready_q_rad]
                    if cmd != "g yes":
                        print(
                            f"  Ready pose target: joints(deg)={r_deg} -> TCP(mm)={r_xyz} (speed<=0.35 rad/s, Enter/Ctrl+C aborts).",
                            flush=True,
                        )
                        print(
                            "  Confirm path & workspace are clear and E-stop is in hand, then type: g yes",
                            flush=True,
                        )
                        continue
                    try:
                        ensure_rtde_connected()
                        print(
                            f"\n>>> MOVING TO READY POSE (<=0.35 rad/s) -> TCP(mm)={r_xyz} (press s/Enter or Ctrl+C to abort) <<<",
                            flush=True,
                        )

                        def _ready_abort() -> str | None:
                            if api is not None and api.process_commands(core, ready_move=True):
                                return "api_operator_pause"
                            if signal_stop.is_set():
                                return "signal"
                            try:
                                rdy, _, _ = select.select([sys.stdin], [], [], 0.0)
                            except (OSError, ValueError):
                                return None
                            if rdy:
                                _ = sys.stdin.readline()
                                return "operator_key"
                            return None

                        def _ready_health() -> str | None:
                            if core.state == ControlState.FAULT:
                                return core.fault_reason or "Fault during ready-pose move"
                            return gripper_worker.check_health() if gripper_worker is not None else None

                        reached, msg = move_to_ready_pose(
                            arm_backend=rtde_backend,
                            arm_mailbox=arm_mailbox,
                            kinematics=kinematics,
                            target_q_rad=ready_q_rad,
                            max_velocity_rad_s=0.35,
                            stale_s=control_cfg.stale_s,
                            max_future_skew_s=control_cfg.max_future_skew_s,
                            abort_check=_ready_abort,
                            health_check=_ready_health,
                            on_stop_failure=core.latch_external_arm_stop_failure,
                        )
                        if reached:
                            print(f"  [READY] Reached ready pose ({msg}); staying PAUSED — press r + Enter to start Touch teleop.", flush=True)
                        else:
                            print(f"  [READY] Stopped early ({msg}); staying PAUSED.", flush=True)
                    except Exception as exc:
                        print(f"  [READY MOVE FAILED] {type(exc).__name__}: {exc}", flush=True)
                        core.request_fault(f"Ready-pose move failed: {exc}")
                    print_menu()
                elif cmd == "r":
                    try:
                        ensure_rtde_connected()
                        if button_policy is not None:
                            button_policy.clear_hold()
                        core.arm(
                            episode_extra_metadata={
                                "mode": "hardware",
                                "host": host,
                                "cameras": camera_hub.metadata() if camera_hub is not None else [],
                                "calibration_manifest": manifest.to_dict(),
                            }
                        )
                        episodes_armed += 1
                        core.ik_worker.start()
                        arm_env0 = arm_mailbox.peek()
                        anchor_pose = kinematics.fk(arm_env0.value.q, include_tcp=True) if arm_env0 is not None else None
                        last_status = 0.0
                        print(
                            f"\n>>> ARMED & STREAMING 125 Hz ({target_mode}, pos_scale={scale_desc}, "
                            f"max_v={max_velocity_rad_s} rad/s) — move Touch gently; s=pause, l=lock orient, c=clutch, q=quit <<<",
                            flush=True,
                        )
                    except Exception as exc:
                        print(f"  [ARM REFUSED] {type(exc).__name__}: {exc}", flush=True)
                        print_menu()
                elif cmd == "k" or cmd == "k yes":
                    try:
                        if core.stop_unconfirmed:
                            if cmd != "k yes":
                                print("  Confirm physical robot & gripper are visibly stationary, then type: k yes", flush=True)
                                continue
                            core.confirm_stop_and_clear_fault(physical_standstill_verified=True)
                            print("  Recovered to PAUSED (explicitly press r to arm).", flush=True)
                        else:
                            core.clear_fault("operator_k")
                            print("  Fault cleared -> PAUSED (explicitly press r to arm).", flush=True)
                    except Exception as exc:
                        print(f"  [RECOVERY FAILED] {type(exc).__name__}: {exc}", flush=True)
                    print_menu()
                elif cmd:
                    print_menu()
    finally:
        signal.signal(signal.SIGINT, prev_sigint)
        signal.signal(signal.SIGTERM, prev_sigterm)
        if core.state == ControlState.ARMED:
            try:
                core.request_pause("hardware_exit_cleanup")
            except Exception as exc:
                cleanup_errors.append(f"core.request_pause: {type(exc).__name__}: {exc}")
        # Stop RTDE reader & arm FIRST before slower auxiliary worker joins.
        reader_stop.set()
        try:
            rtde_close_errs = rtde_backend.close()
            cleanup_errors.extend(f"rtde.close: {e}" for e in rtde_close_errs)
        except Exception as exc:
            cleanup_errors.append(f"rtde.close: {type(exc).__name__}: {exc}")
        if reader_thread is not None:
            reader_thread.join(timeout=1.5)
            if reader_thread.is_alive():
                cleanup_errors.append("rtde_feedback_reader thread did not exit within 1.5s")
        for label, fn in (
            ("desktop_preview.close", preview.close if preview is not None else None),
            ("runtime_api.close", api.close if api is not None else None),
            ("ik_worker.stop", core.ik_worker.stop),
            ("gripper_worker.stop", gripper_worker.stop if gripper_worker is not None else None),
            ("gripper_adapter.disconnect", gripper_adapter.disconnect if gripper_adapter is not None else None),
            ("camera_hub.stop", camera_hub.stop if camera_hub is not None else None),
            ("ros_adapter.close", ros_adapter.close),
            ("state_publisher.close", state_publisher.close if state_publisher is not None else None),
            ("recorder.close", recorder.close if recorder is not None else None),
        ):
            if fn is None:
                continue
            try:
                fn()
            except Exception as exc:
                cleanup_errors.append(f"{label}: {type(exc).__name__}: {exc}")

    rec_stats = recorder.stats() if recorder is not None else None
    summary = {
        "mode": "hardware",
        "host": host,
        "target_mode": target_mode,
        "output_dir": str(run_dir),
        "episodes_armed": episodes_armed,
        "rtde_connected": rtde_connected,
        "final_state": core.state.value,
        "final_pause_reason": core.pause_reason,
        "fault_reason": core.fault_reason,
        "stop_unconfirmed": core.stop_unconfirmed,
        "stop_errors": list(core.stop_errors),
        "recorder_health_error": recorder.check_health() if recorder is not None else None,
        "cleanup_errors": cleanup_errors,
        "committed_ticks": core.committed_ticks,
        "recorded_frames": recorder.flushed_records if recorder is not None else 0,
        "recording_counts": rec_stats,
        "servo_compute_s": {
            "mean": sum(compute_costs_s) / len(compute_costs_s) if compute_costs_s else 0.0,
            "p95": _percentile(compute_costs_s, 95.0),
            "max": max(compute_costs_s, default=0.0),
        },
        "cycle_gap_s": {
            "mean": sum(cycle_gaps_s) / len(cycle_gaps_s) if cycle_gaps_s else 0.0,
            "p95": _percentile(cycle_gaps_s, 95.0),
            "max": max(cycle_gaps_s, default=0.0),
        },
        "physical_hardware_connected": rtde_connected,
        "calibration_hardware_ready": manifest.is_hardware_ready,
    }
    try:
        (run_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    except OSError as exc:
        msg = f"summary.json write failed: {type(exc).__name__}: {exc}"
        cleanup_errors.append(msg)
        print(f"ERROR: {msg}", file=sys.stderr, flush=True)
    return summary
