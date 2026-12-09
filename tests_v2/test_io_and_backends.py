"""Tests for USB gripper worker, camera/recorder isolation, ROS shadow parser, and hardware gate."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
import queue
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

import numpy as np

from teleop_v2.backends import (
    ExistingCameraAdapter,
    FakeArmBackend,
    FakeCameraBackend,
    FakeGripperBackend,
    ReadOnlyRosShadowAdapter,
    verify_hardware_gate,
)
from teleop_v2.config import (
    CalibrationManifest,
    ControlConfig,
    DEFAULT_NOMINAL_URDF,
    MappingConfig,
    NOMINAL_DEMO_JOINTS_RAD,
    TcpOffset,
    UR_JOINT_NAMES,
)
from teleop_v2.control_core import ArmFeedback, ControlState, TeleopControlCore, TouchInput
from teleop_v2.io_workers import AsyncRecorder, CameraHub, GripperButtonPolicy, GripperWorker
from teleop_v2.kinematics import UR3Kinematics
from teleop_v2.mailbox import LatestMailbox
from teleop_v2.runner import refuse_uncalibrated_hardware_cli, run_offline_demo
from teleop_v2.transforms import PoseSE3


class TestGripperAndCameraRecorderIsolation(unittest.TestCase):
    def test_gripper_button_policy_preserves_grey_white_for_gripper_only(self) -> None:
        policy = GripperButtonPolicy(open_position=3, closed_position=227, step_size=8, mode="continuous")
        # Grey closes (+8), white opens (-8), both held -> None (no motion).
        self.assertEqual(policy.compute_target(True, False, 50, 1.0), 58)
        self.assertIsNone(policy.compute_target(True, False, 58, 1.05))  # throttled by interval
        self.assertEqual(policy.compute_target(True, False, 58, 1.15), 66)
        self.assertEqual(policy.compute_target(False, True, 66, 1.20), 58)
        self.assertIsNone(policy.compute_target(True, True, 58, 1.40))
        # At endpoints, duplicate commands are suppressed.
        self.assertIsNone(policy.compute_target(True, False, 227, 2.0))
        self.assertIsNone(policy.compute_target(False, True, 3, 2.5))

        # Binary mode sends full close/open on rising edges only.
        bin_policy = GripperButtonPolicy(open_position=3, closed_position=227, mode="binary")
        self.assertEqual(bin_policy.compute_target(True, False, 3, 1.0), 227)
        self.assertIsNone(bin_policy.compute_target(True, False, 227, 1.5))  # held, no new edge
        self.assertEqual(bin_policy.compute_target(False, True, 227, 2.0), 3)

        # hold_force mode: hold grey -> full close with Robotiq gOBJ==2 force auto-stop;
        # release in free air -> halt at actual_position; release after gOBJ==2 -> keep holding;
        # single tap white -> immediately full open.
        hf = GripperButtonPolicy(open_position=3, closed_position=227, mode="hold_force")
        # 1) Press & hold grey -> send 227 once, no spam while held.
        self.assertEqual(hf.compute_target(True, False, 3, 1.0, object_status=3, requested_position=3), 227)
        self.assertIsNone(hf.compute_target(True, False, 60, 1.2, object_status=0, requested_position=227))
        # 2) Release grey in free air (gOBJ==0 MOVING) -> halt at actual_position (95).
        self.assertEqual(hf.compute_target(False, False, 95, 1.4, object_status=0, requested_position=227), 95)
        # 3) Very quick grey tap before poll sees req=227 -> release still halts at cur instead of closing full.
        self.assertEqual(hf.compute_target(True, False, 95, 2.0, object_status=3, requested_position=95), 227)
        self.assertEqual(hf.compute_target(False, False, 95, 2.04, object_status=3, requested_position=95), 95)
        # 4) Hold grey until Robotiq firmware stops on object (gOBJ==2) -> releasing grey sends None (keeps clamping!).
        self.assertEqual(hf.compute_target(True, False, 95, 3.0, object_status=3, requested_position=95), 227)
        self.assertIsNone(hf.compute_target(False, False, 142, 3.8, object_status=2, requested_position=227))
        # 5) Tap white once -> immediately commands full open (3); releasing white does not interrupt opening.
        self.assertEqual(hf.compute_target(False, True, 142, 4.0, object_status=2, requested_position=227), 3)
        self.assertIsNone(hf.compute_target(False, False, 80, 4.1, object_status=0, requested_position=3))
        # 6) Hold grey all the way to 227 (gOBJ==3, req==227) -> releasing grey sends None.
        self.assertEqual(hf.compute_target(True, False, 3, 5.0, object_status=3, requested_position=3), 227)
        self.assertIsNone(hf.compute_target(False, False, 227, 6.0, object_status=3, requested_position=227))
        # 7) sync_idle keeps rising-edge tracking intact across PAUSED -> ARMED.
        hf.sync_idle(True, False)
        self.assertIsNone(hf.compute_target(True, False, 3, 7.0, object_status=3, requested_position=3))
        hf.sync_idle(False, False)
        self.assertEqual(hf.compute_target(True, False, 3, 7.1, object_status=3, requested_position=3), 227)

    def test_gripper_worker_coalesces_commands_never_auto_activates_or_retries_write(self) -> None:
        # 1) Latest-command coalescing: rapid writes overwrite pending slot, no backlog.
        backend = FakeGripperBackend(io_delay_s=0.01)
        worker = GripperWorker(backend, poll_hz=20.0)
        for target in (20, 40, 60, 80, 120):
            worker.submit_target(target)
        worker.step_once()
        snap_ok = worker.latest_snapshot()
        self.assertIsNotNone(snap_ok)
        self.assertEqual(snap_ok.motor_current_ma, 120)  # type: ignore[union-attr]
        self.assertIn(snap_ok.object_status, (0, 3))  # type: ignore[union-attr]
        stats = worker.stats()
        self.assertEqual(stats["commands_submitted"], 5)
        self.assertEqual(stats["commands_overwritten"], 4)
        self.assertEqual(stats["commands_sent"], 1)
        self.assertEqual(backend.move_history, [120])
        self.assertEqual(backend.activate_calls, 0)

        # 2) Hardware fault (fault=5) -> latches fault, NEVER calls activate(), and blocks further move()!
        faults: list[str] = []
        fault_backend = FakeGripperBackend(ready=False, fault=5)
        w2 = GripperWorker(fault_backend, poll_hz=10.0, on_fault=faults.append)
        snap = w2.step_once()
        self.assertIsNotNone(snap)
        self.assertFalse(snap.ready)  # type: ignore[union-attr]
        self.assertEqual(fault_backend.activate_calls, 0)
        self.assertEqual(len(faults), 1)
        self.assertIsNotNone(w2.check_health())
        # Subsequent submit_target while faulted MUST NOT write move() to USB!
        w2.submit_target(100)
        w2.step_once()
        self.assertEqual(fault_backend.move_calls, 0)

        # 3) Unactivated gripper at startup (ready=False, fault=0) stays PAUSED without spamming FAULT,
        # blocks arm(), and never auto-activates!
        unact_faults: list[str] = []
        unact_backend = FakeGripperBackend(ready=False, fault=0)
        w_unact = GripperWorker(unact_backend, poll_hz=10.0, on_fault=unact_faults.append)
        snap_unact = w_unact.step_once()
        self.assertIsNotNone(snap_unact)
        self.assertFalse(snap_unact.ready)  # type: ignore[union-attr]
        self.assertEqual(unact_faults, [])
        self.assertEqual(unact_backend.activate_calls, 0)

        # 4) Failed write -> NEVER retries move()!
        faults3: list[str] = []
        write_fail_backend = FakeGripperBackend(fail_on_move=True)
        w3 = GripperWorker(write_fail_backend, poll_hz=10.0, on_fault=faults3.append)
        w3.submit_target(100)
        w3.step_once()
        self.assertEqual(write_fail_backend.move_calls, 1)
        self.assertEqual(write_fail_backend.activate_calls, 0)
        self.assertEqual(len(faults3), 1)

        # 5) P1-3: request_stop() followed immediately by stop() MUST flush backend.stop()!
        stop_backend = FakeGripperBackend(io_delay_s=0.005)
        w_stop = GripperWorker(stop_backend, poll_hz=10.0)
        w_stop.start()
        time.sleep(0.02)
        w_stop.request_stop()
        w_stop.stop()
        self.assertGreaterEqual(stop_backend.stop_calls, 1)

    def test_gripper_clear_fault_recovery_and_non_recording_freshness_guard(self) -> None:
        """P1-2: clear_fault() clears gripper error; non-recording mode catches unready/stale gripper pre-send."""
        g_backend = FakeGripperBackend(ready=True, fault=0)
        arm_backend = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
        arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox("arm", fault_on_regression=True)
        touch_mb: LatestMailbox[TouchInput] = LatestMailbox("touch", fault_on_regression=True)
        cfg = ControlConfig(
            rate_hz=125.0,
            max_duration_s=5.0,
            gripper_enabled=True,
            recording_enabled=False,
        )
        g_worker = GripperWorker(g_backend, poll_hz=20.0)
        core = TeleopControlCore(
            control_config=cfg,
            mapping_config=MappingConfig(),
            kinematics=UR3Kinematics(),
            arm_backend=arm_backend,
            arm_mailbox=arm_mb,
            touch_mailbox=touch_mb,
            gripper_port=g_worker,
        )
        g_worker._on_fault = core.request_fault
        g_worker.step_once()

        now_m, now_w = time.monotonic(), time.time()
        arm_mb.put(arm_backend.read_feedback(), source_ts=now_w - 0.01, recv_monotonic=now_m)
        touch_mb.put(
            TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
            source_ts=now_w - 0.01,
            recv_monotonic=now_m,
        )
        core.arm()
        self.assertTrue(core.step_once().committed)
        sends_before = arm_backend.send_count

        # Inject gripper hardware fault while ARMED (with recording_enabled=False).
        g_backend.inject_fault(fault_code=9, ready=False)
        g_worker.step_once()
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertEqual(arm_backend.send_count, sends_before)
        # While queued gripper stop has not yet been executed on USB owner, clear_fault must refuse.
        self.assertTrue(core.gripper_stop_pending)
        with self.assertRaises(RuntimeError):
            core.clear_fault("premature_before_gripper_stop_exec")

        # Recover backend externally and execute queued gripper stop on USB owner -> stop confirmed!
        g_backend.inject_fault(fault_code=0, ready=True)
        g_worker.step_once()
        self.assertGreaterEqual(g_backend.stop_calls, 1)
        self.assertFalse(core.gripper_stop_pending)
        core.clear_fault("operator_inspected_gripper")
        self.assertEqual(core.state, ControlState.PAUSED)
        now_m, now_w = time.monotonic(), time.time()
        arm_mb.put(arm_backend.read_feedback(), source_ts=now_w - 0.005, recv_monotonic=now_m)
        touch_mb.put(
            TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
            source_ts=now_w - 0.005,
            recv_monotonic=now_m,
        )
        core.arm()
        self.assertEqual(core.state, ControlState.ARMED)

    def test_slow_usb_and_slow_recorder_do_not_block_servo(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            summary = run_offline_demo(
                output_root=Path(tmp),
                target_mode="pose_6d",
                duration_s=1.0,
                slow_usb_delay_s=0.060,
                slow_record_delay_s=0.045,
            )
            self.assertEqual(summary["final_state"], "PAUSED")
            self.assertIsNone(summary["fault_reason"])
            self.assertTrue(summary["trajectory_maxima"]["limits_verified"])
            self.assertGreater(summary["committed_ticks"], 80)
            self.assertGreaterEqual(summary["recorded_frames"], 8)
            # Servo max compute time must remain far below both injected 45ms/60ms slow I/O delays!
            self.assertLess(summary["servo_compute_s"]["max"], 0.008)
            self.assertEqual(summary["slow_io_isolation"]["gripper_activate_calls"], 0)
            # Check no per-cycle synchronous JSON files; telemetry.jsonl + episode_meta.json exist.
            ep_dir = Path(summary["output_dir"]) / "episode_0"
            self.assertTrue((ep_dir / "episode_meta.json").is_file())
            self.assertTrue((ep_dir / "telemetry.jsonl").is_file())
            self.assertFalse((ep_dir / "sync").exists())
            rows = [json.loads(line) for line in (ep_dir / "telemetry.jsonl").read_text().splitlines() if line.strip()]
            self.assertEqual(len(rows), summary["recorded_frames"])
            for field in (
                "arm_source_unix",
                "touch_source_unix",
                "touch_input_pose",
                "target_pose",
                "target_q",
                "candidate_q",
                "committed_q",
                "actual_q",
                "gripper_observed_unix",
                "cameras",
            ):
                self.assertIn(field, rows[0])

    def test_recorder_queue_full_and_worker_crash_fault_control_core(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            # 1) Queue overflow inside TeleopControlCore latches FAULT and calls stop_servo (no silent drop).
            arm_mb1: LatestMailbox[ArmFeedback] = LatestMailbox("arm_ovf", fault_on_regression=True)
            touch_mb1: LatestMailbox[TouchInput] = LatestMailbox("touch_ovf", fault_on_regression=True)
            arm_b1 = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
            cfg1 = ControlConfig(
                rate_hz=125.0,
                record_hz=125.0,
                max_duration_s=5.0,
                gripper_enabled=False,
                recording_enabled=True,
                record_queue_maxsize=2,
            )
            rec = AsyncRecorder(Path(tmp) / "full", maxsize=2, write_delay_s=0.30)
            core1 = TeleopControlCore(
                control_config=cfg1,
                mapping_config=MappingConfig(),
                kinematics=UR3Kinematics(),
                arm_backend=arm_b1,
                arm_mailbox=arm_mb1,
                touch_mailbox=touch_mb1,
                recorder=rec,
            )
            rec.set_fault_callback(core1.request_fault)
            now_m, now_w = time.monotonic(), time.time()
            base_w1 = now_w - 0.02
            arm_mb1.put(arm_b1.read_feedback(), source_ts=base_w1, recv_monotonic=now_m)
            touch_mb1.put(
                TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                source_ts=base_w1,
                recv_monotonic=now_m,
            )
            core1.arm()
            try:
                for i in range(1, 15):
                    now_m = time.monotonic()
                    ts = min(time.time(), base_w1 + i * 1e-4)
                    arm_mb1.put(arm_b1.read_feedback(), source_ts=ts, recv_monotonic=now_m)
                    touch_mb1.put(
                        TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                        source_ts=ts,
                        recv_monotonic=now_m,
                    )
                    core1.step_once()
                    if core1.state == ControlState.FAULT:
                        break
                    time.sleep(0.0085)
                self.assertEqual(core1.state, ControlState.FAULT)
                self.assertIn("queue full", (core1.fault_reason or "").lower())
                self.assertGreaterEqual(arm_b1.stop_count, 1)
            finally:
                try:
                    rec.close(timeout_s=2.0)
                except RuntimeError:
                    pass

            # 2) Worker disk crash propagates to TeleopControlCore -> FAULT!
            arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox("arm", fault_on_regression=True)
            touch_mb: LatestMailbox[TouchInput] = LatestMailbox("touch", fault_on_regression=True)
            arm_backend = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
            cfg = ControlConfig(
                rate_hz=125.0,
                record_hz=125.0,
                max_duration_s=5.0,
                gripper_enabled=False,
                recording_enabled=True,
            )
            rec_crash = AsyncRecorder(Path(tmp) / "crash", maxsize=16, fail_after_writes=1)
            core = TeleopControlCore(
                control_config=cfg,
                mapping_config=MappingConfig(),
                kinematics=UR3Kinematics(),
                arm_backend=arm_backend,
                arm_mailbox=arm_mb,
                touch_mailbox=touch_mb,
                recorder=rec_crash,
            )
            rec_crash.set_fault_callback(core.request_fault)
            now_m, now_w = time.monotonic(), time.time()
            base_w = now_w - 0.02
            arm_mb.put(arm_backend.read_feedback(), source_ts=base_w, recv_monotonic=now_m)
            touch_mb.put(
                TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                source_ts=base_w,
                recv_monotonic=now_m,
            )
            core.arm()
            for i in range(1, 15):
                now_m = time.monotonic()
                ts = min(time.time(), base_w + i * 1e-4)
                arm_mb.put(arm_backend.read_feedback(), source_ts=ts, recv_monotonic=now_m)
                touch_mb.put(
                    TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                    source_ts=ts,
                    recv_monotonic=now_m,
                )
                core.step_once()
                time.sleep(0.01)
                if core.state == ControlState.FAULT:
                    break
            self.assertEqual(core.state, ControlState.FAULT)
            self.assertIn("Recorder", core.fault_reason or "")
            self.assertGreaterEqual(arm_backend.stop_count, 1)
            try:
                rec_crash.close(timeout_s=2.0)
            except RuntimeError:
                pass

    def test_camera_worker_crash_faults_control_core_and_arm_requires_initial_frame(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox("arm_cam", fault_on_regression=True)
            touch_mb: LatestMailbox[TouchInput] = LatestMailbox("touch_cam", fault_on_regression=True)
            arm_backend = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
            cfg = ControlConfig(
                rate_hz=125.0,
                record_hz=10.0,
                max_duration_s=5.0,
                gripper_enabled=False,
                recording_enabled=True,
            )
            rec = AsyncRecorder(Path(tmp), maxsize=16)
            cam = FakeCameraBackend(name="cam_fail", fps=100.0, fail_after_frames=3)
            core_holder: list[TeleopControlCore] = []
            hub = CameraHub([cam], on_fault=lambda r: core_holder[0].request_fault(r) if core_holder else None)
            core = TeleopControlCore(
                control_config=cfg,
                mapping_config=MappingConfig(),
                kinematics=UR3Kinematics(),
                arm_backend=arm_backend,
                arm_mailbox=arm_mb,
                touch_mailbox=touch_mb,
                camera_hub=hub,
                recorder=rec,
            )
            core_holder.append(core)
            now_m, now_w = time.monotonic(), time.time()
            arm_mb.put(arm_backend.read_feedback(), source_ts=now_w - 0.02, recv_monotonic=now_m)
            touch_mb.put(
                TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                source_ts=now_w - 0.02,
                recv_monotonic=now_m,
            )
            # P1-6: arm() must refuse before any camera frame is available!
            with self.assertRaises(RuntimeError):
                core.arm()

            hub.start()
            try:
                # Wait for 1st frame, arm, send a tick, then wait for injected crash after 3rd frame.
                deadline = time.monotonic() + 1.0
                while hub._samplers[0].latest_ref() is None and time.monotonic() < deadline:
                    time.sleep(0.005)
                if core.state == ControlState.PAUSED:
                    now_m, now_w = time.monotonic(), time.time()
                    arm_mb.put(arm_backend.read_feedback(), source_ts=now_w - 0.005, recv_monotonic=now_m)
                    touch_mb.put(
                        TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                        source_ts=now_w - 0.005,
                        recv_monotonic=now_m,
                    )
                    core.arm()
                    core.step_once()
                deadline = time.monotonic() + 1.5
                while core.state != ControlState.FAULT and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertEqual(core.state, ControlState.FAULT)
                self.assertIn("Camera cam_fail", core.fault_reason or "")
                self.assertIsNotNone(hub.check_health())
            finally:
                hub.stop()
                rec.close(timeout_s=2.0)

        # P1-7: ExistingCameraAdapter propagates underlying last_error instead of swallowing it.
        adapter = ExistingCameraAdapter("realsense", "cam_err", "123", save_depth=True)
        adapter._cam = SimpleNamespace(last_error="USB stream lost", _thread=None)
        with self.assertRaises(RuntimeError):
            adapter.read_frame()

        # RGB-only camera (save_depth=False): streams color without depth and writes zero *_depth.npy files.
        with tempfile.TemporaryDirectory() as tmp:
            rgb_cam = FakeCameraBackend(name="cam_rgb", width=16, height=12, save_depth=False, fps=30.0)
            rgb_hub = CameraHub([rgb_cam])
            rgb_rec = AsyncRecorder(Path(tmp), maxsize=16)
            try:
                rgb_hub.start()
                ep = rgb_rec.start_episode({"mode": "rgb_only_test"})
                deadline = time.monotonic() + 1.0
                refs = {}
                while time.monotonic() < deadline:
                    try:
                        refs = rgb_hub.snapshot_refs(stale_s=0.30)
                        break
                    except RuntimeError:
                        time.sleep(0.01)
                self.assertIn("cam_rgb", refs)
                self.assertIsNone(refs["cam_rgb"].depth)
                rgb_rec.enqueue_nowait({"episode": ep, "frame": 0, "record_unix": time.time(), "camera_refs": refs})
            finally:
                rgb_hub.stop()
                rgb_rec.close(timeout_s=2.0)
            cam_dir = Path(tmp) / "episode_0" / "cameras" / "cam_rgb"
            self.assertTrue((cam_dir / "000000_color.npy").exists())
            self.assertFalse((cam_dir / "000000_depth.npy").exists())
            row = json.loads((Path(tmp) / "episode_0" / "telemetry.jsonl").read_text(encoding="utf-8").splitlines()[0])
            self.assertIsNone(row["cameras"]["cam_rgb"]["depth_file"])


class TestRosShadowParserAndHardwareGate(unittest.TestCase):
    def test_ros_shadow_parser_preserves_timestamps_units_and_validates_frames(self) -> None:
        mono_now = [100.0]
        wall_now = [1_700_000_000.5]
        arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox(
            "ros_arm",
            fault_on_regression=True,
            clock_monotonic=lambda: mono_now[0],
            clock_wall=lambda: wall_now[0],
        )
        touch_mb: LatestMailbox[TouchInput] = LatestMailbox(
            "ros_touch",
            fault_on_regression=True,
            clock_monotonic=lambda: mono_now[0],
            clock_wall=lambda: wall_now[0],
        )
        adapter = ReadOnlyRosShadowAdapter(
            mapping_config=MappingConfig(touch_pose_units="m", touch_pose_frame_id="/map", ur_tcp_frame_id="base"),
            arm_mailbox=arm_mb,
            touch_mailbox=touch_mb,
            tcp_stale_s=0.30,
            clock_monotonic=lambda: mono_now[0],
        )
        t_sec = 1_700_000_000
        pose_msg = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec, nanosec=123_000_000), frame_id="/map"),
            pose=SimpleNamespace(
                position=SimpleNamespace(x=0.1, y=-0.2, z=0.3),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )
        adapter.ingest_touch_pose_msg(pose_msg)
        env = touch_mb.peek()
        self.assertIsNotNone(env)
        self.assertAlmostEqual(env.source_ts, t_sec + 0.123, places=6)  # type: ignore[union-attr]
        self.assertEqual(env.value.pose.position_m, (0.1, -0.2, 0.3))  # type: ignore[union-attr]

        # Arm TCP pose + joint states with reordered joint names.
        tcp_msg = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec, nanosec=220_000_000), frame_id="base"),
            pose=SimpleNamespace(
                position=SimpleNamespace(x=0.15, y=-0.22, z=0.35),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )
        adapter.ingest_arm_tcp_msg(tcp_msg)
        self.assertAlmostEqual(adapter.latest_tcp_source_ts or 0.0, t_sec + 0.22, places=6)

        rev_names = list(reversed(UR_JOINT_NAMES))
        rev_pos = list(reversed(NOMINAL_DEMO_JOINTS_RAD))
        joint_msg = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec, nanosec=250_000_000), frame_id="base"),
            name=rev_names,
            position=rev_pos,
            velocity=[0.0] * 6,
        )
        adapter.ingest_arm_joint_msg(joint_msg)
        arm_env = arm_mb.peek()
        self.assertIsNotNone(arm_env)
        self.assertEqual(arm_env.value.q, NOMINAL_DEMO_JOINTS_RAD)  # type: ignore[union-attr]
        self.assertIsNotNone(arm_env.value.tcp_pose)  # type: ignore[union-attr]

        # P1-7: Once TCP goes stale (>0.30s), subsequent joint feedback MUST drop stale tcp_pose -> None!
        mono_now[0] += 0.35
        wall_now[0] += 0.35
        joint_msg2 = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec, nanosec=600_000_000), frame_id="base"),
            name=rev_names,
            position=rev_pos,
            velocity=[0.0] * 6,
        )
        adapter.ingest_arm_joint_msg(joint_msg2)
        self.assertIsNone(arm_mb.peek().value.tcp_pose)  # type: ignore[union-attr]

        # P1-7: Regressive TCP timestamp latches error!
        reg_tcp = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec, nanosec=100_000_000), frame_id="base"),
            pose=tcp_msg.pose,
        )
        adapter.ingest_arm_tcp_msg(reg_tcp)
        self.assertIsNotNone(arm_mb.latched_error)

        # Wrong frame_id latches reader error immediately.
        bad_pose_msg = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec, nanosec=300_000_000), frame_id="world"),
            pose=pose_msg.pose,
        )
        adapter.ingest_touch_pose_msg(bad_pose_msg)
        self.assertIsNotNone(touch_mb.latched_error)

    def test_hardware_gate_refuses_nominal_boolean_whitespace_and_invalid_urdf(self) -> None:
        nominal = CalibrationManifest.nominal_default()
        self.assertFalse(nominal.is_hardware_ready)
        self.assertGreaterEqual(len(nominal.hardware_blockers()), 5)

        # Even flipping ALL booleans true while pointing at nominal ur3_nominal.urdf MUST still fail!
        nominal_sha = hashlib.sha256(DEFAULT_NOMINAL_URDF.read_bytes()).hexdigest()
        fake_calibrated = CalibrationManifest(
            controller_model="UR3_CB3",
            polyscope_version_prefix="3.15.8",
            urdf_path=str(DEFAULT_NOMINAL_URDF),
            urdf_sha256=nominal_sha,
            kinematics_is_nominal=False,
            kinematics_calibration_source="claimed",
            fk_vs_controller_tcp_max_pos_err_m=0.0005,
            fk_vs_controller_tcp_max_rot_err_rad=0.001,
            tcp_offset=TcpOffset(xyz=(0.0, 0.0, 0.14), rpy=(0.0, 0.0, 0.0), calibrated=True, source="cal_sheet"),
            touch_r_align_calibrated=True,
            touch_r_align_source="cal_sheet",
            rtde_cb3_verified=True,
            calibrated_by="tester",
            calibrated_at="2026-12-01",
        )
        self.assertFalse(fake_calibrated.is_hardware_ready)
        self.assertTrue(any("nominal" in b.lower() for b in fake_calibrated.hardware_blockers()))

        # P1-5: JSON bool False for FK errors, whitespace audit fields, "3.150", non-URDF file MUST all fail!
        with tempfile.TemporaryDirectory() as tmp:
            bogus_urdf = Path(tmp) / "not_a_urdf.txt"
            bogus_urdf.write_text("hello world", encoding="utf-8")
            bogus_sha = hashlib.sha256(bogus_urdf.read_bytes()).hexdigest()
            manifest_path = Path(tmp) / "bad_cal.json"
            manifest_path.write_text(
                json.dumps(
                    {
                        "controller_model": "UR3_CB3",
                        "polyscope_version_prefix": "3.150",
                        "urdf_path": str(bogus_urdf),
                        "urdf_sha256": bogus_sha,
                        "kinematics_is_nominal": False,
                        "kinematics_calibration_source": "   ",
                        "fk_vs_controller_tcp_max_pos_err_m": False,
                        "fk_vs_controller_tcp_max_rot_err_rad": False,
                        "tcp_offset": {"xyz": [0.0, 0.0, 0.14], "rpy": [0.0, 0.0, 0.0], "calibrated": True, "source": "  "},
                        "touch_r_align_calibrated": True,
                        "touch_r_align_source": " ",
                        "rtde_cb3_verified": True,
                        "calibrated_by": " ",
                        "calibrated_at": " ",
                    }
                ),
                encoding="utf-8",
            )
            loaded = CalibrationManifest.from_json_file(manifest_path)
            blockers = loaded.hardware_blockers()
            self.assertFalse(loaded.is_hardware_ready)
            self.assertTrue(any("3.15.x" in b for b in blockers))
            self.assertTrue(any("kinematic chain" in b for b in blockers))
            self.assertTrue(any("position verification" in b for b in blockers))
            self.assertTrue(any("rotation verification" in b for b in blockers))
            self.assertTrue(any("touch_rot_basis" in b for b in blockers))
            self.assertTrue(any("calibrated_by" in b for b in blockers))

            # Verify touch_rot_basis forwards cleanly from CalibrationManifest -> MappingConfig
            # and invalid non-SO(3) touch_rot_basis is rejected by hardware_blockers().
            bad_basis_manifest = CalibrationManifest(
                touch_rot_basis=((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0)),
                touch_rot_basis_calibrated=True,
                touch_rot_basis_source="bad_reflection",
            )
            self.assertTrue(any("invalid touch_rot_basis" in b for b in bad_basis_manifest.hardware_blockers()))
            good_map_cfg = loaded.build_mapping_config()
            self.assertEqual(good_map_cfg.touch_rot_basis, loaded.touch_rot_basis)
            self.assertFalse(good_map_cfg.touch_rot_basis_calibrated)

        with self.assertRaises(RuntimeError):
            verify_hardware_gate(fake_calibrated, is_tty=True)
        with self.assertRaises(RuntimeError):
            verify_hardware_gate(fake_calibrated, is_tty=False)
        with self.assertRaises(RuntimeError):
            refuse_uncalibrated_hardware_cli(None)

    def test_offline_demo_relative_joint_mode_also_passes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            summary = run_offline_demo(
                output_root=Path(tmp),
                target_mode="relative_joint",
                duration_s=0.5,
                slow_usb_delay_s=0.02,
                slow_record_delay_s=0.02,
            )
            self.assertEqual(summary["final_state"], "PAUSED")
            self.assertIsNone(summary["fault_reason"])
            self.assertFalse(summary["stop_unconfirmed"])
            self.assertIsNone(summary["recorder_health_error"])
            self.assertEqual(summary["cleanup_errors"], [])
            self.assertTrue(summary["trajectory_maxima"]["limits_verified"])
            self.assertFalse(summary["physical_hardware_connected"])

    def test_gripper_worker_join_timeout_blocks_restart_preserves_single_owner_and_recovers(self) -> None:
        """R2: Blocked read_status past stop timeout must retain thread, report error, block restart, peak readers == 1."""
        entered = threading.Event()
        release = threading.Event()
        active_lock = threading.Lock()
        active = {"cur": 0, "peak": 0}
        faults: list[str] = []

        class _BlockedGripper(FakeGripperBackend):
            def read_status(self):
                with active_lock:
                    active["cur"] += 1
                    active["peak"] = max(active["peak"], active["cur"])
                    entered.set()
                release.wait(5.0)
                try:
                    return super().read_status()
                finally:
                    with active_lock:
                        active["cur"] -= 1

        backend = _BlockedGripper(ready=True)
        worker = GripperWorker(backend, poll_hz=50.0, on_fault=faults.append)
        worker.start()
        self.assertTrue(entered.wait(2.0), "Blocked read_status did not enter in time")
        old_thread = worker._thread
        self.assertIsNotNone(old_thread)

        with self.assertRaises(TimeoutError):
            worker.stop(timeout_s=0.05)

        assert old_thread is not None
        self.assertTrue(old_thread.is_alive())
        self.assertIs(worker._thread, old_thread)
        self.assertIsNotNone(worker.check_health())
        self.assertGreaterEqual(len(faults), 1)

        # Must refuse both clear_error() masking and start() restart while old thread is alive!
        with self.assertRaises(RuntimeError):
            worker.clear_error()
        with self.assertRaises(RuntimeError):
            worker.start()
        self.assertEqual(active["peak"], 1)

        # Release old blocked call -> old thread sees its per-run stop_event and exits cleanly.
        release.set()
        old_thread.join(timeout=2.0)
        self.assertFalse(old_thread.is_alive())

        # Finalize shutdown with stop(), then require explicit clear_error() before restart.
        worker.stop(timeout_s=1.0)
        self.assertIsNone(worker._thread)
        with self.assertRaises(RuntimeError):
            worker.start()
        worker.clear_error()
        self.assertIsNone(worker.check_health())

        # Clean restart spawns a single new owner thread; peak concurrent readers remains 1.
        entered.clear()
        worker.start()
        self.assertTrue(entered.wait(2.0))
        self.assertEqual(active["peak"], 1)
        worker.stop(timeout_s=1.0)
        self.assertIsNone(worker._thread)
        self.assertEqual(active["peak"], 1)

    def test_camera_sampler_and_hub_join_timeout_preserves_single_reader_and_stops_others(self) -> None:
        """R2: Blocked camera read_frame retains handle, blocks restart, still stops healthy cameras in CameraHub."""
        entered = threading.Event()
        release = threading.Event()
        active_lock = threading.Lock()
        active = {"cur": 0, "peak": 0}
        stop_calls = {"blocked": 0, "healthy": 0}

        class _BlockedCamera(FakeCameraBackend):
            def read_frame(self):
                with active_lock:
                    active["cur"] += 1
                    active["peak"] = max(active["peak"], active["cur"])
                    entered.set()
                release.wait(5.0)
                try:
                    return super().read_frame()
                finally:
                    with active_lock:
                        active["cur"] -= 1

            def stop(self) -> None:
                stop_calls["blocked"] += 1
                super().stop()

        class _TrackedHealthyCamera(FakeCameraBackend):
            def stop(self) -> None:
                stop_calls["healthy"] += 1
                super().stop()

        cam_blocked = _BlockedCamera(name="cam_blocked", fps=50.0)
        cam_healthy = _TrackedHealthyCamera(name="cam_healthy", fps=50.0)
        hub = CameraHub([cam_blocked, cam_healthy])
        hub.start()
        self.assertTrue(entered.wait(2.0))
        old_thread = hub._samplers[0]._thread
        self.assertIsNotNone(old_thread)

        # hub.stop() MUST report timeout on cam_blocked AND still stop cam_healthy!
        with self.assertRaises(RuntimeError) as ctx:
            hub.stop(timeout_s=0.05)
        self.assertIn("cam_blocked", str(ctx.exception))
        self.assertEqual(stop_calls["healthy"], 1)
        # Must NOT call blocked camera source.stop() concurrently with live read_frame!
        self.assertEqual(stop_calls["blocked"], 0)
        assert old_thread is not None
        self.assertTrue(old_thread.is_alive())
        self.assertIs(hub._samplers[0]._thread, old_thread)
        self.assertIsNotNone(hub.check_health())

        with self.assertRaises(RuntimeError):
            hub._samplers[0].clear_error()
        with self.assertRaises(RuntimeError):
            hub._samplers[0].start()
        self.assertEqual(active["peak"], 1)

        # Release blocked read -> old thread terminates -> finalize via hub.stop() calls source.stop() cleanly.
        release.set()
        old_thread.join(timeout=2.0)
        self.assertFalse(old_thread.is_alive())
        hub.stop(timeout_s=1.0)
        self.assertEqual(stop_calls["blocked"], 1)
        hub.clear_error()
        self.assertIsNone(hub.check_health())

        # Clean restart works with single reader per camera.
        entered.clear()
        hub.start()
        self.assertTrue(entered.wait(2.0))
        self.assertEqual(active["peak"], 1)
        hub.stop(timeout_s=1.0)
        self.assertEqual(active["peak"], 1)

    def test_gripper_worker_overlapping_stop_never_discards_new_generation_handle(self) -> None:
        """R2b: Overlapping stop A / stop B + restart must never clear T2's handle or allow dual USB readers."""
        block_new = {"enabled": False}
        entered = threading.Event()
        release = threading.Event()
        two_seen = threading.Event()
        count_lock = threading.Lock()
        counts = {"readers": 0, "peak": 0}

        class _OverlapGripper(FakeGripperBackend):
            def read_status(self):
                if block_new["enabled"]:
                    with count_lock:
                        counts["readers"] += 1
                        counts["peak"] = max(counts["peak"], counts["readers"])
                        entered.set()
                        if counts["readers"] >= 2:
                            two_seen.set()
                    try:
                        if not release.wait(5.0):
                            raise TimeoutError("test cleanup timeout")
                    finally:
                        with count_lock:
                            counts["readers"] -= 1
                return super().read_status()

        backend = _OverlapGripper(ready=True)
        worker = GripperWorker(backend, poll_hz=100.0)
        worker.start()
        t1 = worker._thread
        assert t1 is not None
        orig_join = t1.join
        first_join_done = threading.Event()
        allow_first_resume = threading.Event()

        def scheduled_join(timeout=None):
            orig_join(timeout)
            if threading.current_thread().name == "r2b-gripper-stop-a":
                first_join_done.set()
                if not allow_first_resume.wait(5.0):
                    raise TimeoutError("barrier timeout")

        t1.join = scheduled_join  # type: ignore[method-assign]
        stop_a_errors: list[Exception] = []

        def run_stop_a() -> None:
            try:
                worker.stop(timeout_s=1.0)
            except Exception as exc:
                stop_a_errors.append(exc)

        stopper_a = threading.Thread(target=run_stop_a, name="r2b-gripper-stop-a")
        stopper_a.start()
        self.assertTrue(first_join_done.wait(2.0))

        # Stop B finalizes T1 cleanly; then start() launches generation 2 (T2).
        worker.stop(timeout_s=1.0)
        self.assertIsNone(worker._thread)
        block_new["enabled"] = True
        worker.start()
        t2 = worker._thread
        t2_stop_ev = worker._stop_thread
        assert t2 is not None
        self.assertTrue(entered.wait(2.0))

        # Now let stale stop A resume after T1.join() -> MUST NOT touch T2!
        allow_first_resume.set()
        stopper_a.join(timeout=2.0)
        self.assertFalse(stopper_a.is_alive())
        self.assertEqual(stop_a_errors, [])
        self.assertTrue(t2.is_alive())
        self.assertIs(worker._thread, t2)
        self.assertIs(worker._stop_thread, t2_stop_ev)
        self.assertFalse(t2_stop_ev.is_set())
        self.assertIsNone(worker.check_health())

        # Calling start() again while T2 is alive must be idempotent (NO T3, NO dual reader!).
        worker.start()
        self.assertIs(worker._thread, t2)
        self.assertFalse(two_seen.is_set())
        self.assertEqual(counts["peak"], 1)

        release.set()
        worker.stop(timeout_s=2.0)
        self.assertFalse(t2.is_alive())
        self.assertIsNone(worker._thread)
        self.assertEqual(counts["peak"], 1)

    def test_camera_sampler_overlapping_stop_and_source_stop_boundary(self) -> None:
        """R2b: Stale stop must not clear T2 or close new source; start() must refuse while source.stop() runs."""
        from teleop_v2.io_workers import CameraSampler

        block_read = {"enabled": False}
        read_entered = threading.Event()
        read_release = threading.Event()
        source_stop_block = {"enabled": False}
        source_stop_entered = threading.Event()
        source_stop_release = threading.Event()
        lock = threading.Lock()
        stats = {"readers": 0, "peak": 0, "starts": 0, "stops": 0}

        class _OverlapCamera(FakeCameraBackend):
            def start(self) -> None:
                with lock:
                    stats["starts"] += 1
                super().start()

            def stop(self) -> None:
                if source_stop_block["enabled"]:
                    source_stop_entered.set()
                    if not source_stop_release.wait(5.0):
                        raise TimeoutError("source.stop barrier timeout")
                with lock:
                    stats["stops"] += 1
                super().stop()

            def read_frame(self):
                if block_read["enabled"]:
                    with lock:
                        stats["readers"] += 1
                        stats["peak"] = max(stats["peak"], stats["readers"])
                        read_entered.set()
                    try:
                        if not read_release.wait(5.0):
                            raise TimeoutError("read_frame barrier timeout")
                    finally:
                        with lock:
                            stats["readers"] -= 1
                return super().read_frame()

        cam = _OverlapCamera(name="cam_r2b", fps=100.0)
        sampler = CameraSampler(cam)

        # Part A: Overlapping stop A / stop B + start(T2) -> stale stop A must not touch T2 or close gen-2 source.
        sampler.start()
        t1 = sampler._thread
        assert t1 is not None
        orig_join = t1.join
        first_join_done = threading.Event()
        allow_first_resume = threading.Event()

        def scheduled_join(timeout=None):
            orig_join(timeout)
            if threading.current_thread().name == "r2b-cam-stop-a":
                first_join_done.set()
                if not allow_first_resume.wait(5.0):
                    raise TimeoutError("cam barrier timeout")

        t1.join = scheduled_join  # type: ignore[method-assign]
        stop_a_errors: list[Exception] = []

        def run_stop_a() -> None:
            try:
                sampler.stop(timeout_s=1.0)
            except Exception as exc:
                stop_a_errors.append(exc)

        stopper_a = threading.Thread(target=run_stop_a, name="r2b-cam-stop-a")
        stopper_a.start()
        self.assertTrue(first_join_done.wait(2.0))

        # Stop B finalizes T1 and stops gen-1 source cleanly.
        sampler.stop(timeout_s=1.0)
        self.assertEqual(stats["stops"], 1)
        self.assertIsNone(sampler._thread)

        # Start generation 2 (T2).
        block_read["enabled"] = True
        sampler.start()
        t2 = sampler._thread
        assert t2 is not None
        self.assertEqual(stats["starts"], 2)
        self.assertTrue(cam._running)
        self.assertTrue(read_entered.wait(2.0))

        # Resume stale stop A -> MUST NOT lose T2 or call source.stop() on gen-2!
        allow_first_resume.set()
        stopper_a.join(timeout=2.0)
        self.assertFalse(stopper_a.is_alive())
        self.assertEqual(stop_a_errors, [])
        self.assertIs(sampler._thread, t2)
        self.assertTrue(t2.is_alive())
        self.assertTrue(cam._running)
        self.assertEqual(stats["stops"], 1)
        self.assertIsNone(sampler.check_health())

        # Second start() is idempotent (no T3, peak readers stays 1).
        sampler.start()
        self.assertIs(sampler._thread, t2)
        self.assertEqual(stats["peak"], 1)

        # Part B: While stop B is inside source.stop(), concurrent start() MUST be refused and
        # concurrent stop C must wait without calling source.stop() twice.
        source_stop_block["enabled"] = True
        read_release.set()
        stop_b_errors: list[Exception] = []
        stop_c_errors: list[Exception] = []

        stopper_b = threading.Thread(target=lambda: self._run_capture(sampler.stop, stop_b_errors), name="r2b-cam-stop-b")
        stopper_b.start()
        self.assertTrue(source_stop_entered.wait(2.0))

        with self.assertRaises(RuntimeError):
            sampler.start()
        with self.assertRaises(RuntimeError):
            sampler.clear_error()

        stopper_c = threading.Thread(target=lambda: self._run_capture(sampler.stop, stop_c_errors), name="r2b-cam-stop-c")
        stopper_c.start()
        # Release source.stop() -> both stop B and stop C finish cleanly, source.stop() called once for gen 2!
        source_stop_release.set()
        stopper_b.join(timeout=2.0)
        stopper_c.join(timeout=2.0)
        self.assertEqual(stop_b_errors, [])
        self.assertEqual(stop_c_errors, [])
        self.assertEqual(stats["stops"], 2)
        self.assertEqual(stats["peak"], 1)
        self.assertIsNone(sampler._thread)

        # Now a fresh start() succeeds cleanly.
        source_stop_block["enabled"] = False
        block_read["enabled"] = False
        sampler.start()
        self.assertEqual(stats["starts"], 3)
        sampler.stop(timeout_s=1.0)
        self.assertEqual(stats["stops"], 3)

    @staticmethod
    def _run_capture(fn, errors: list[Exception]) -> None:
        try:
            fn(timeout_s=2.0)
        except Exception as exc:
            errors.append(exc)

    def test_recorder_final_flush_close_cross_episode_and_multi_stream_errors_propagate(self) -> None:
        """R3: Flush/close failures on final close, multi-stream cleanup, and episode rollover must propagate."""

        class _MockStream:
            def __init__(self, *, fail_flush: bool = False, fail_close: bool = False) -> None:
                self.fail_flush = fail_flush
                self.fail_close = fail_close
                self.writes = 0
                self.flushes = 0
                self.closes = 0

            def write(self, data: str) -> int:
                self.writes += 1
                return len(data)

            def flush(self) -> None:
                self.flushes += 1
                if self.fail_flush:
                    raise OSError("injected ENOSPC on flush")

            def close(self) -> None:
                self.closes += 1
                if self.fail_close:
                    raise OSError("injected EIO on close")

        # Case 1: Final flush fails (exact Codex probe) + multi-stream still cleans remaining stream!
        with tempfile.TemporaryDirectory() as tmp:
            faults: list[str] = []
            rec = AsyncRecorder(Path(tmp), on_fault=faults.append)
            bad_stream = _MockStream(fail_flush=True, fail_close=True)
            good_stream = _MockStream(fail_flush=False, fail_close=False)
            with rec._lock:
                rec._streams[0] = bad_stream
                rec._streams[1] = good_stream
                rec._unflushed_by_ep[0] = 3
                rec._unflushed_by_ep[1] = 2
                rec._buffered_records = 5
                rec._written_records = 5

            with self.assertRaises(RuntimeError) as ctx:
                rec.close()
            self.assertIn("episode 0 telemetry flush failed", str(ctx.exception))
            self.assertIn("episode 0 telemetry close failed", str(ctx.exception))
            # Bad stream attempted both flush and close; good stream STILL flushed & closed!
            self.assertEqual(bad_stream.flushes, 1)
            self.assertEqual(bad_stream.closes, 1)
            self.assertEqual(good_stream.flushes, 1)
            self.assertEqual(good_stream.closes, 1)
            # Honest counters: only good_stream's 2 records are counted as flushed; bad_stream's 3 are NOT!
            self.assertEqual(rec.buffered_records, 5)
            self.assertEqual(rec.flushed_records, 2)
            self.assertIsNotNone(rec.check_health())
            self.assertGreaterEqual(len(rec.close_errors), 2)
            self.assertGreaterEqual(len(faults), 1)

        # Case 2: Flush succeeds but close() fails -> still fails close() & latches health error!
        with tempfile.TemporaryDirectory() as tmp:
            rec = AsyncRecorder(Path(tmp))
            close_fail = _MockStream(fail_flush=False, fail_close=True)
            with rec._lock:
                rec._streams[0] = close_fail
                rec._unflushed_by_ep[0] = 1
            with self.assertRaises(RuntimeError) as ctx:
                rec.close()
            self.assertIn("close failed", str(ctx.exception))
            self.assertEqual(close_fail.flushes, 1)
            self.assertEqual(close_fail.closes, 1)
            self.assertEqual(rec.flushed_records, 1)
            self.assertIsNotNone(rec.check_health())

        # Case 3: Cross-episode rollover flush failure propagates into worker fault & on_fault!
        with tempfile.TemporaryDirectory() as tmp:
            fault_ev = threading.Event()
            faults_ep: list[str] = []

            def _on_fault(msg: str) -> None:
                faults_ep.append(msg)
                fault_ev.set()

            rec = AsyncRecorder(Path(tmp), on_fault=_on_fault)
            ep0_stream = _MockStream(fail_flush=True, fail_close=False)
            rec.start_episode({"ep": 0})
            with rec._lock:
                rec._streams[0] = ep0_stream
            # Frame 1 (frame % 10 != 0) stays buffered without flushing yet.
            rec.enqueue_nowait({"episode": 0, "frame": 1, "value": 1})
            rec.start_episode({"ep": 1})
            # Episode 1 triggers rollover flush+close on episode 0 -> MUST fault!
            rec.enqueue_nowait({"episode": 1, "frame": 0, "value": 2})
            self.assertTrue(fault_ev.wait(2.0), "Cross-episode flush failure did not trigger fault")
            self.assertIn("episode 0 telemetry flush failed", faults_ep[0])
            self.assertEqual(ep0_stream.flushes, 1)
            self.assertEqual(ep0_stream.closes, 1)
            self.assertEqual(rec.buffered_records, 1)
            self.assertEqual(rec.flushed_records, 0)
            with self.assertRaises(RuntimeError):
                rec.close()

    def test_cli_nonzero_exit_on_recorder_flush_failure_and_unwritable_summary(self) -> None:
        """R3: CLI must exit non-zero and emit stderr when cleanup/recorder/summary write fails."""
        import importlib.util
        import io
        from contextlib import redirect_stderr, redirect_stdout
        from unittest import mock

        cli_path = Path(__file__).resolve().parents[1] / "teleop_v2.py"
        spec = importlib.util.spec_from_file_location("teleop_v2_cli", cli_path)
        assert spec is not None and spec.loader is not None
        cli_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cli_mod)

        with tempfile.TemporaryDirectory() as tmp:
            # Inject a final recorder flush failure while running real offline CLI path.
            orig_close_streams = AsyncRecorder._close_streams

            def _failing_close(self_rec):
                errs = orig_close_streams(self_rec)
                msg = "episode 0 telemetry flush failed: OSError: injected CLI ENOSPC"
                with self_rec._lock:
                    self_rec._close_errors.append(msg)
                self_rec._latch_recorder_error(msg)
                return errs + [msg]

            stdout_buf = io.StringIO()
            stderr_buf = io.StringIO()
            with mock.patch.object(AsyncRecorder, "_close_streams", _failing_close):
                with redirect_stdout(stdout_buf), redirect_stderr(stderr_buf):
                    rc = cli_mod.main(
                        ["--mode", "offline", "--duration-s", "0.3", "--output-root", tmp]
                    )
            self.assertEqual(rc, 1)
            self.assertIn("injected CLI ENOSPC", stderr_buf.getvalue())
            summary = json.loads(stdout_buf.getvalue())
            self.assertTrue(any("injected CLI ENOSPC" in e for e in summary["cleanup_errors"]))
            self.assertIsNotNone(summary["recorder_health_error"])
            # summary.json was STILL written on disk despite cleanup error!
            summary_path = Path(summary["output_dir"]) / "summary.json"
            self.assertTrue(summary_path.is_file())

        # Also verify unwritable disk on summary.json write still emits stderr + exits non-zero!
        with tempfile.TemporaryDirectory() as tmp:
            orig_write_text = Path.write_text

            def _fail_summary_write(self_path: Path, *args, **kwargs):
                if self_path.name == "summary.json":
                    raise OSError("ENOSPC writing summary.json")
                return orig_write_text(self_path, *args, **kwargs)

            stdout_buf2 = io.StringIO()
            stderr_buf2 = io.StringIO()
            with mock.patch.object(Path, "write_text", _fail_summary_write):
                with redirect_stdout(stdout_buf2), redirect_stderr(stderr_buf2):
                    rc2 = cli_mod.main(
                        ["--mode", "offline", "--duration-s", "0.3", "--output-root", tmp]
                    )
            self.assertEqual(rc2, 1)
            self.assertIn("ENOSPC writing summary.json", stderr_buf2.getvalue())
            summary2 = json.loads(stdout_buf2.getvalue())
            self.assertTrue(any("summary.json write failed" in e for e in summary2["cleanup_errors"]))

    def test_calibration_manifest_strict_json_rejects_string_bools_nulls_and_nondict(self) -> None:
        """Opus P1 + audit P1: string booleans ('false'/'0'/'no'), JSON null, non-dict, and bool-as-number must be rejected."""
        import importlib.util
        import io
        from contextlib import redirect_stderr, redirect_stdout

        cli_path = Path(__file__).resolve().parents[1] / "teleop_v2.py"
        spec = importlib.util.spec_from_file_location("teleop_v2_cli_gate", cli_path)
        assert spec is not None and spec.loader is not None
        cli_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cli_mod)

        with tempfile.TemporaryDirectory() as tmp:
            # 1) String booleans on every boolean field must raise ValueError (never bool("false") -> True).
            for key, bad_val in (
                ("rtde_cb3_verified", "false"),
                ("rtde_cb3_verified", "0"),
                ("rtde_cb3_verified", "no"),
                ("rtde_cb3_verified", 1),
                ("touch_r_align_calibrated", "false"),
                ("touch_rot_basis_calibrated", "false"),
                ("kinematics_is_nominal", "false"),
            ):
                p = Path(tmp) / f"strbool_{key}_{bad_val}.json"
                p.write_text(json.dumps({key: bad_val}), encoding="utf-8")
                with self.assertRaises(ValueError, msg=f"Expected ValueError for {key}={bad_val!r}"):
                    CalibrationManifest.from_json_file(p)

            # Nested tcp_offset.calibrated string bool must also raise ValueError.
            p_tcp_bool = Path(tmp) / "tcp_strbool.json"
            p_tcp_bool.write_text(
                json.dumps({"tcp_offset": {"xyz": [0.0, 0.0, 0.14], "rpy": [0.0, 0.0, 0.0], "calibrated": "false", "source": "s"}}),
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                CalibrationManifest.from_json_file(p_tcp_bool)

            # 2) JSON null on required provenance strings must raise ValueError (never str(None) -> "None").
            for key in (
                "calibrated_by",
                "calibrated_at",
                "kinematics_calibration_source",
                "touch_r_align_source",
                "touch_rot_basis_source",
            ):
                p = Path(tmp) / f"null_{key}.json"
                p.write_text(json.dumps({key: None}), encoding="utf-8")
                with self.assertRaises(ValueError, msg=f"Expected ValueError for {key}=null"):
                    CalibrationManifest.from_json_file(p)

            p_tcp_src_null = Path(tmp) / "tcp_src_null.json"
            p_tcp_src_null.write_text(json.dumps({"tcp_offset": {"source": None}}), encoding="utf-8")
            with self.assertRaises(ValueError):
                CalibrationManifest.from_json_file(p_tcp_src_null)

            # 3) Non-dict JSON root, null tcp_offset, and bool in numeric array must raise ValueError.
            for idx, payload in enumerate(
                (
                    [],
                    None,
                    {"tcp_offset": None},
                    {"tcp_offset": {"xyz": [True, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0], "calibrated": False, "source": "s"}},
                )
            ):
                p = Path(tmp) / f"shape_{idx}.json"
                p.write_text(json.dumps(payload), encoding="utf-8")
                with self.assertRaises(ValueError):
                    CalibrationManifest.from_json_file(p)

            # 4) CLI --mode hardware refuses string-bool JSON cleanly with exit code 2 (no unhandled traceback).
            p_cli = Path(tmp) / "cli_bad_bool.json"
            p_cli.write_text(json.dumps({"rtde_cb3_verified": "false"}), encoding="utf-8")
            out_buf, err_buf = io.StringIO(), io.StringIO()
            with redirect_stdout(out_buf), redirect_stderr(err_buf):
                rc = cli_mod.main(["--mode", "hardware", "--calibration", str(p_cli)])
            self.assertEqual(rc, 2)
            self.assertIn("JSON boolean", err_buf.getvalue())

        # 5) Direct Python construction with non-bool strings also refused by hardware_blockers().
        direct_bad = CalibrationManifest(rtde_cb3_verified="false")  # type: ignore[arg-type]
        self.assertFalse(direct_bad.is_hardware_ready)
        self.assertTrue(any("RTDE" in b for b in direct_bad.hardware_blockers()))

        # 6) ControlConfig / MappingConfig reject bool masquerading as int/float and out-of-range skew.
        with self.assertRaises(ValueError):
            ControlConfig(record_queue_maxsize=True).validate()  # type: ignore[arg-type]
        with self.assertRaises(ValueError):
            ControlConfig(max_future_skew_s=0.1).validate()
        with self.assertRaises(ValueError):
            MappingConfig(position_scale=True).validate()  # type: ignore[arg-type]

    def test_real_gripper_worker_hung_and_io_error_latch_stop_unconfirmed(self) -> None:
        """Opus P2-1: Real GripperWorker must raise in request_stop() when USB thread is blocked/hung or I/O-errored."""
        # Part A: Blocked/timed-out USB thread -> request_stop() raises -> TeleopControlCore latches stop_unconfirmed!
        entered = threading.Event()
        release = threading.Event()

        class _StuckGripper(FakeGripperBackend):
            def read_status(self):
                if self.read_calls >= 1:
                    entered.set()
                    release.wait(5.0)
                return super().read_status()

        stuck_backend = _StuckGripper(ready=True)
        g_worker = GripperWorker(stuck_backend, poll_hz=100.0)
        arm_backend = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
        arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox("arm_gs", fault_on_regression=True)
        touch_mb: LatestMailbox[TouchInput] = LatestMailbox("touch_gs", fault_on_regression=True)
        cfg = ControlConfig(rate_hz=125.0, gripper_enabled=True, recording_enabled=False)
        core = TeleopControlCore(
            control_config=cfg,
            mapping_config=MappingConfig(),
            kinematics=UR3Kinematics(),
            arm_backend=arm_backend,
            arm_mailbox=arm_mb,
            touch_mailbox=touch_mb,
            gripper_port=g_worker,
        )
        g_worker._on_fault = core.request_fault
        g_worker.start()
        try:
            self.assertTrue(entered.wait(2.0))
            now_m, now_w = time.monotonic(), time.time()
            arm_mb.put(arm_backend.read_feedback(), source_ts=now_w - 0.01, recv_monotonic=now_m)
            touch_mb.put(
                TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                source_ts=now_w - 0.01,
                recv_monotonic=now_m,
            )
            core.arm()
            self.assertTrue(core.step_once().committed)

            # Force stop timeout on g_worker -> triggers core.request_fault -> calls g_worker.request_stop() -> RAISES!
            with self.assertRaises(TimeoutError):
                g_worker.stop(timeout_s=0.05)
            self.assertEqual(core.state, ControlState.FAULT)
            self.assertTrue(core.stop_unconfirmed)
            self.assertIn("gripper stop error", core.stop_unconfirmed_reason or "")
            with self.assertRaises(RuntimeError):
                core.clear_fault()
        finally:
            release.set()
            g_worker.stop(timeout_s=2.0)

        # Part B: USB I/O write failure -> request_stop() raises -> latches stop_unconfirmed until explicit recovery!
        io_backend = FakeGripperBackend(ready=True, fail_on_move=True)
        w_io = GripperWorker(io_backend, poll_hz=20.0)
        arm_b2 = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
        arm_mb2: LatestMailbox[ArmFeedback] = LatestMailbox("arm_gio", fault_on_regression=True)
        touch_mb2: LatestMailbox[TouchInput] = LatestMailbox("touch_gio", fault_on_regression=True)
        core2 = TeleopControlCore(
            control_config=cfg,
            mapping_config=MappingConfig(),
            kinematics=UR3Kinematics(),
            arm_backend=arm_b2,
            arm_mailbox=arm_mb2,
            touch_mailbox=touch_mb2,
            gripper_port=w_io,
        )
        w_io._on_fault = core2.request_fault
        w_io.step_once()
        now_m, now_w = time.monotonic(), time.time()
        arm_mb2.put(arm_b2.read_feedback(), source_ts=now_w - 0.01, recv_monotonic=now_m)
        touch_mb2.put(
            TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
            source_ts=now_w - 0.01,
            recv_monotonic=now_m,
        )
        core2.arm()
        self.assertTrue(core2.step_once().committed)
        w_io.submit_target(100)
        w_io.step_once()  # triggers USB I/O failure -> core2 fault -> w_io.request_stop() raises -> stop_unconfirmed!
        self.assertEqual(core2.state, ControlState.FAULT)
        self.assertTrue(core2.stop_unconfirmed)
        with self.assertRaises(RuntimeError):
            core2.clear_fault()
        # Recover gripper explicitly and run worker thread so bounded stop write actually executes!
        io_backend._fail_on_move = False
        w_io.clear_error()
        w_io.start()
        try:
            now_m, now_w = time.monotonic(), time.time()
            arm_mb2.put(arm_b2.read_feedback(), source_ts=now_w - 0.005, recv_monotonic=now_m)
            core2.confirm_stop_and_clear_fault(physical_standstill_verified=True)
            self.assertEqual(core2.state, ControlState.PAUSED)
            self.assertFalse(core2.stop_unconfirmed)
            self.assertGreaterEqual(io_backend.stop_calls, 1)
        finally:
            w_io.stop(timeout_s=2.0)

    def test_r4_01_late_gripper_stop_failure_after_paused_after_fault_and_pending_rearm(self) -> None:
        """R4-01: Async gripper stop write failure after PAUSED or FAULT, pending re-arm, and bounded wait timeout."""

        class _ControllableStopGripper(FakeGripperBackend):
            def __init__(self, *, fail_stop: bool = True, stop_delay_s: float = 0.0) -> None:
                super().__init__(ready=True)
                self.fail_stop = fail_stop
                self.stop_delay_s = stop_delay_s
                self.stop_attempts = 0
                self.stop_entered = threading.Event()
                self.stop_release: threading.Event | None = None

            def stop(self) -> None:
                self.stop_attempts += 1
                self.stop_entered.set()
                if self.stop_release is not None:
                    self.stop_release.wait(5.0)
                if self.stop_delay_s > 0.0:
                    time.sleep(self.stop_delay_s)
                if self.fail_stop:
                    raise OSError("injected async USB stop write failure")
                super().stop()

        cfg = ControlConfig(rate_hz=125.0, gripper_enabled=True, recording_enabled=False)

        # Case 1: Late stop write failure AFTER PAUSED + refusing re-arm while pending + real recovery!
        g_b1 = _ControllableStopGripper(fail_stop=True)
        w1 = GripperWorker(g_b1, poll_hz=50.0)
        arm1 = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
        arm_mb1: LatestMailbox[ArmFeedback] = LatestMailbox("arm_r401_1", fault_on_regression=True)
        touch_mb1: LatestMailbox[TouchInput] = LatestMailbox("touch_r401_1", fault_on_regression=True)
        core1 = TeleopControlCore(
            control_config=cfg,
            mapping_config=MappingConfig(),
            kinematics=UR3Kinematics(),
            arm_backend=arm1,
            arm_mailbox=arm_mb1,
            touch_mailbox=touch_mb1,
            gripper_port=w1,
        )
        w1._on_fault = core1.request_fault
        w1.step_once()
        now_m, now_w = time.monotonic(), time.time()
        arm_mb1.put(arm1.read_feedback(), source_ts=now_w - 0.01, recv_monotonic=now_m)
        touch_mb1.put(
            TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
            source_ts=now_w - 0.01,
            recv_monotonic=now_m,
        )
        core1.arm()
        self.assertTrue(core1.step_once().committed)

        # Pause returns PAUSED immediately without blocking on USB, with gripper stop PENDING.
        core1.request_pause("operator_pause")
        self.assertEqual(core1.state, ControlState.PAUSED)
        self.assertTrue(core1.gripper_stop_pending)
        # Re-arming while gripper stop is STILL pending MUST be refused!
        with self.assertRaises(RuntimeError):
            core1.arm()

        # Now USB owner consumes the queued stop AFTER PAUSED and fails!
        w1.step_once()
        self.assertEqual(g_b1.stop_attempts, 1)
        self.assertEqual(g_b1.stop_calls, 0)
        self.assertEqual(core1.state, ControlState.FAULT)
        self.assertTrue(core1.stop_unconfirmed)
        self.assertFalse(core1.gripper_stop_pending)

        # Ordinary clear_fault() and arm() MUST both be blocked!
        with self.assertRaises(RuntimeError):
            core1.clear_fault()
        with self.assertRaises(RuntimeError):
            core1.arm()

        # Even if a subsequent status poll succeeds, stop is STILL unconfirmed until stop write actually succeeds!
        w1.step_once()
        self.assertTrue(core1.stop_unconfirmed)
        with self.assertRaises(RuntimeError):
            core1.clear_fault()

        # Restore stop write, start worker thread, and recover via explicit physical confirmation -> PAUSED only.
        g_b1.fail_stop = False
        w1.start()
        try:
            now_m, now_w = time.monotonic(), time.time()
            arm_mb1.put(arm1.read_feedback(), source_ts=now_w - 0.005, recv_monotonic=now_m)
            receipt = core1.confirm_stop_and_clear_fault(physical_standstill_verified=True)
            self.assertEqual(receipt["state"], "PAUSED")
            self.assertEqual(core1.state, ControlState.PAUSED)
            self.assertFalse(core1.stop_unconfirmed)
            self.assertEqual(g_b1.stop_calls, 1)
            # Only explicit subsequent arm() succeeds.
            now_m, now_w = time.monotonic(), time.time()
            arm_mb1.put(arm1.read_feedback(), source_ts=now_w - 0.002, recv_monotonic=now_m)
            touch_mb1.put(
                TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                source_ts=now_w - 0.002,
                recv_monotonic=now_m,
            )
            core1.arm()
            self.assertEqual(core1.state, ControlState.ARMED)
            core1.request_pause("cleanup")
        finally:
            w1.stop(timeout_s=2.0)

        # Case 2: Late stop write failure AFTER core is ALREADY FAULT (e.g. tracking gap fault)!
        g_b2 = _ControllableStopGripper(fail_stop=True)
        w2 = GripperWorker(g_b2, poll_hz=50.0)
        arm2 = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
        arm_mb2: LatestMailbox[ArmFeedback] = LatestMailbox("arm_r401_2", fault_on_regression=True)
        touch_mb2: LatestMailbox[TouchInput] = LatestMailbox("touch_r401_2", fault_on_regression=True)
        core2 = TeleopControlCore(
            control_config=cfg,
            mapping_config=MappingConfig(),
            kinematics=UR3Kinematics(),
            arm_backend=arm2,
            arm_mailbox=arm_mb2,
            touch_mailbox=touch_mb2,
            gripper_port=w2,
        )
        w2._on_fault = core2.request_fault
        w2.step_once()
        now_m, now_w = time.monotonic(), time.time()
        arm_mb2.put(arm2.read_feedback(), source_ts=now_w - 0.01, recv_monotonic=now_m)
        touch_mb2.put(
            TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
            source_ts=now_w - 0.01,
            recv_monotonic=now_m,
        )
        core2.arm()
        self.assertTrue(core2.step_once().committed)
        # Trigger FAULT first (arm stop succeeds, gripper stop is queued pending).
        core2.request_fault("tracking_gap_before_gripper_stop")
        self.assertEqual(core2.state, ControlState.FAULT)
        self.assertTrue(core2.gripper_stop_pending)
        with self.assertRaises(RuntimeError):
            core2.clear_fault()
        # Late gripper stop write fails while core is ALREADY FAULT -> must escalate to stop_unconfirmed!
        w2.step_once()
        self.assertEqual(core2.state, ControlState.FAULT)
        self.assertTrue(core2.stop_unconfirmed)
        self.assertIn("Stop unconfirmed", core2.fault_reason or "")
        with self.assertRaises(RuntimeError):
            core2.clear_fault()

        # Case 3: Non-blocking pause with slow USB stop (150 ms) + bounded recovery wait timeout!
        g_b3 = _ControllableStopGripper(fail_stop=False)
        g_b3.stop_release = threading.Event()
        w3 = GripperWorker(g_b3, poll_hz=100.0)
        arm3 = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
        arm_mb3: LatestMailbox[ArmFeedback] = LatestMailbox("arm_r401_3", fault_on_regression=True)
        touch_mb3: LatestMailbox[TouchInput] = LatestMailbox("touch_r401_3", fault_on_regression=True)
        core3 = TeleopControlCore(
            control_config=cfg,
            mapping_config=MappingConfig(),
            kinematics=UR3Kinematics(),
            arm_backend=arm3,
            arm_mailbox=arm_mb3,
            touch_mailbox=touch_mb3,
            gripper_port=w3,
        )
        w3._on_fault = core3.request_fault
        w3.start()
        try:
            deadline = time.monotonic() + 1.0
            while w3.latest_snapshot() is None and time.monotonic() < deadline:
                time.sleep(0.005)
            now_m, now_w = time.monotonic(), time.time()
            arm_mb3.put(arm3.read_feedback(), source_ts=now_w - 0.01, recv_monotonic=now_m)
            touch_mb3.put(
                TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                source_ts=now_w - 0.01,
                recv_monotonic=now_m,
            )
            core3.arm()
            self.assertTrue(core3.step_once().committed)
            # Pause must remain non-blocking (< 50 ms) even while USB backend.stop() is blocked!
            t0 = time.monotonic()
            core3.request_pause("slow_usb_stop_pause")
            self.assertLess(time.monotonic() - t0, 0.05)
            self.assertTrue(g_b3.stop_entered.wait(2.0))
            self.assertTrue(core3.gripper_stop_pending)
            # Bounded recovery wait times out cleanly while USB stop is blocked -> latches stop_unconfirmed!
            with self.assertRaises(RuntimeError):
                core3.confirm_stop_and_clear_fault(
                    physical_standstill_verified=True, gripper_stop_wait_s=0.05
                )
            self.assertTrue(core3.stop_unconfirmed)
            # Unblock USB stop -> confirm succeeds and transitions to PAUSED.
            g_b3.stop_release.set()
            now_m, now_w = time.monotonic(), time.time()
            arm_mb3.put(arm3.read_feedback(), source_ts=now_w - 0.002, recv_monotonic=now_m)
            rec3 = core3.confirm_stop_and_clear_fault(
                physical_standstill_verified=True, gripper_stop_wait_s=1.0
            )
            self.assertEqual(rec3["state"], "PAUSED")
            self.assertFalse(core3.stop_unconfirmed)
            self.assertEqual(g_b3.stop_calls, 1)
        finally:
            if g_b3.stop_release is not None:
                g_b3.stop_release.set()
            w3.stop(timeout_s=2.0)

    def test_r5_01_late_ack_never_clears_latched_stop_unconfirmed_and_timeout_escalates_fault(self) -> None:
        """R5-01: Late software stop ACK clears pending ONLY, never a latched stop_unconfirmed;
        recovery wait timeout must escalate PAUSED->FAULT; never-failed pending->confirmed still allows arm()."""
        cfg = ControlConfig(rate_hz=125.0, gripper_enabled=True, recording_enabled=False)

        # Case A: Move I/O failure latches FAULT + stop_unconfirmed -> subsequent ordinary worker ticks
        # MUST NOT clear stop_unconfirmed or allow ordinary clear_fault()/arm()!
        io_backend = FakeGripperBackend(ready=True, fail_on_move=True)
        w_a = GripperWorker(io_backend, poll_hz=100.0)
        arm_a = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
        arm_mb_a: LatestMailbox[ArmFeedback] = LatestMailbox("arm_r501_a", fault_on_regression=True)
        touch_mb_a: LatestMailbox[TouchInput] = LatestMailbox("touch_r501_a", fault_on_regression=True)
        core_a = TeleopControlCore(
            control_config=cfg,
            mapping_config=MappingConfig(),
            kinematics=UR3Kinematics(),
            arm_backend=arm_a,
            arm_mailbox=arm_mb_a,
            touch_mailbox=touch_mb_a,
            gripper_port=w_a,
        )
        w_a._on_fault = core_a.request_fault
        w_a.step_once()
        now_m, now_w = time.monotonic(), time.time()
        arm_mb_a.put(arm_a.read_feedback(), source_ts=now_w - 0.01, recv_monotonic=now_m)
        touch_mb_a.put(
            TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
            source_ts=now_w - 0.01,
            recv_monotonic=now_m,
        )
        core_a.arm()
        self.assertTrue(core_a.step_once().committed)

        w_a.submit_target(100)
        w_a.step_once()  # move write fails -> core FAULT + request_stop raises -> stop_unconfirmed=True
        self.assertEqual(core_a.state, ControlState.FAULT)
        self.assertTrue(core_a.stop_unconfirmed)

        # Even after another ordinary worker tick (and even if someone manually runs a stop write),
        # stop_unconfirmed MUST stay latched until full explicit confirm_stop_and_clear_fault()!
        io_backend._fail_on_move = False
        w_a.step_once()
        self.assertEqual(core_a.state, ControlState.FAULT)
        self.assertTrue(core_a.stop_unconfirmed)
        with self.assertRaises(RuntimeError):
            core_a.clear_fault("must_not_bypass_r5_01_case_a")
        with self.assertRaises(RuntimeError):
            core_a.arm()

        # Case B: PAUSED with slow USB stop -> confirm_stop_and_clear_fault times out -> MUST escalate to FAULT;
        # after late ACK finishes, pending becomes False BUT state stays FAULT & stop_unconfirmed stays True!
        class _SlowStopGripper(FakeGripperBackend):
            def __init__(self) -> None:
                super().__init__(ready=True)
                self.entered = threading.Event()
                self.release = threading.Event()
                self.done = threading.Event()

            def stop(self) -> None:
                self.entered.set()
                self.release.wait(5.0)
                super().stop()
                self.done.set()

        slow_b = _SlowStopGripper()
        w_b = GripperWorker(slow_b, poll_hz=100.0)
        arm_b = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
        arm_mb_b: LatestMailbox[ArmFeedback] = LatestMailbox("arm_r501_b", fault_on_regression=True)
        touch_mb_b: LatestMailbox[TouchInput] = LatestMailbox("touch_r501_b", fault_on_regression=True)
        core_b = TeleopControlCore(
            control_config=cfg,
            mapping_config=MappingConfig(),
            kinematics=UR3Kinematics(),
            arm_backend=arm_b,
            arm_mailbox=arm_mb_b,
            touch_mailbox=touch_mb_b,
            gripper_port=w_b,
        )
        w_b._on_fault = core_b.request_fault
        w_b.start()
        try:
            deadline = time.monotonic() + 1.0
            while w_b.latest_snapshot() is None and time.monotonic() < deadline:
                time.sleep(0.005)
            now_m, now_w = time.monotonic(), time.time()
            arm_mb_b.put(arm_b.read_feedback(), source_ts=now_w - 0.01, recv_monotonic=now_m)
            touch_mb_b.put(
                TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                source_ts=now_w - 0.01,
                recv_monotonic=now_m,
            )
            core_b.arm()
            self.assertTrue(core_b.step_once().committed)

            core_b.request_pause("operator_pause")
            self.assertEqual(core_b.state, ControlState.PAUSED)
            self.assertTrue(slow_b.entered.wait(2.0))
            self.assertTrue(core_b.gripper_stop_pending)

            # Bounded recovery wait times out -> MUST escalate from PAUSED to FAULT + stop_unconfirmed=True!
            with self.assertRaises(RuntimeError):
                core_b.confirm_stop_and_clear_fault(
                    physical_standstill_verified=True, gripper_stop_wait_s=0.02
                )
            self.assertEqual(core_b.state, ControlState.FAULT)
            self.assertTrue(core_b.stop_unconfirmed)
            self.assertTrue(core_b.gripper_stop_pending)

            # Release slow stop -> late software ACK completes; pending clears, BUT FAULT + stop_unconfirmed STAY latched!
            slow_b.release.set()
            self.assertTrue(slow_b.done.wait(2.0))
            self.assertTrue(w_b.wait_stop_confirmed(timeout_s=1.0).confirmed)
            self.assertFalse(core_b.gripper_stop_pending)
            self.assertEqual(core_b.state, ControlState.FAULT)
            self.assertTrue(core_b.stop_unconfirmed)

            # Without a full successful confirm_stop_and_clear_fault(), BOTH clear_fault() and arm() MUST refuse!
            with self.assertRaises(RuntimeError):
                core_b.clear_fault("must_not_bypass_after_late_ack")
            with self.assertRaises(RuntimeError):
                core_b.arm()

            # Full successful explicit recovery now unlocks FAULT -> PAUSED; subsequent explicit arm() succeeds.
            now_m, now_w = time.monotonic(), time.time()
            arm_mb_b.put(arm_b.read_feedback(), source_ts=now_w - 0.002, recv_monotonic=now_m)
            rec_b = core_b.confirm_stop_and_clear_fault(physical_standstill_verified=True)
            self.assertEqual(rec_b["state"], "PAUSED")
            self.assertEqual(core_b.state, ControlState.PAUSED)
            self.assertFalse(core_b.stop_unconfirmed)
            self.assertEqual(slow_b.stop_calls, 1)

            # Case C: Normal never-failed pending -> confirmed path still permits direct explicit arm()!
            now_m, now_w = time.monotonic(), time.time()
            arm_mb_b.put(arm_b.read_feedback(), source_ts=now_w - 0.001, recv_monotonic=now_m)
            touch_mb_b.put(
                TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                source_ts=now_w - 0.001,
                recv_monotonic=now_m,
            )
            core_b.arm()
            self.assertEqual(core_b.state, ControlState.ARMED)
            self.assertTrue(core_b.step_once().committed)
            slow_b.entered.clear()
            slow_b.done.clear()
            slow_b.release.clear()
            core_b.request_pause("normal_never_failed_pause")
            self.assertEqual(core_b.state, ControlState.PAUSED)
            self.assertFalse(core_b.stop_unconfirmed)
            self.assertTrue(core_b.gripper_stop_pending)
            with self.assertRaises(RuntimeError):
                core_b.arm()  # still pending -> refused
            slow_b.release.set()
            self.assertTrue(slow_b.done.wait(2.0))
            self.assertTrue(w_b.wait_stop_confirmed(timeout_s=1.0).confirmed)
            self.assertFalse(core_b.gripper_stop_pending)
            self.assertFalse(core_b.stop_unconfirmed)
            # Never failed -> direct explicit arm() succeeds without needing confirm_stop_and_clear_fault!
            now_m, now_w = time.monotonic(), time.time()
            arm_mb_b.put(arm_b.read_feedback(), source_ts=now_w - 0.001, recv_monotonic=now_m)
            touch_mb_b.put(
                TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                source_ts=now_w - 0.001,
                recv_monotonic=now_m,
            )
            core_b.arm()
            self.assertEqual(core_b.state, ControlState.ARMED)
            core_b.request_pause("cleanup_c")
        finally:
            slow_b.release.set()
            w_b.stop(timeout_s=2.0)

    def test_camera_sampler_slow_source_start_does_not_block_check_health(self) -> None:
        """Opus P2-4: Slow source.start() must execute off _lifecycle_lock so check_health() never stalls."""
        from teleop_v2.io_workers import CameraSampler

        start_entered = threading.Event()
        start_release = threading.Event()

        class _SlowStartCamera(FakeCameraBackend):
            def start(self) -> None:
                start_entered.set()
                start_release.wait(5.0)
                super().start()

        cam = _SlowStartCamera(name="cam_slow_start", fps=50.0)
        sampler = CameraSampler(cam)
        start_errors: list[Exception] = []

        def run_start() -> None:
            try:
                sampler.start()
            except Exception as exc:
                start_errors.append(exc)

        t_start = threading.Thread(target=run_start, daemon=True)
        t_start.start()
        self.assertTrue(start_entered.wait(2.0))

        # check_health() must return immediately (not blocked by source.start()).
        t0 = time.monotonic()
        self.assertIsNone(sampler.check_health())
        self.assertLess(time.monotonic() - t0, 0.2)

        # Concurrent start/stop/clear_error during source.start() are cleanly refused.
        with self.assertRaises(RuntimeError):
            sampler.start()
        with self.assertRaises(RuntimeError):
            sampler.stop()
        with self.assertRaises(RuntimeError):
            sampler.clear_error()

        start_release.set()
        t_start.join(timeout=2.0)
        self.assertEqual(start_errors, [])
        sampler.stop(timeout_s=1.0)

    def test_shadow_configurable_future_skew_and_tcp_wall_clock_freshness(self) -> None:
        """Opus P2-2 + audit P2: max_future_skew_s is configurable and TCP pose checks wall-clock freshness."""
        mono = [100.0]
        wall = [1_700_000_000.0]
        arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox(
            "ros_arm_skew",
            fault_on_regression=True,
            max_future_skew_s=0.015,
            clock_monotonic=lambda: mono[0],
            clock_wall=lambda: wall[0],
        )
        touch_mb: LatestMailbox[TouchInput] = LatestMailbox(
            "ros_touch_skew",
            fault_on_regression=True,
            max_future_skew_s=0.015,
            clock_monotonic=lambda: mono[0],
            clock_wall=lambda: wall[0],
        )
        adapter = ReadOnlyRosShadowAdapter(
            mapping_config=MappingConfig(touch_pose_units="m", touch_pose_frame_id="/map", ur_tcp_frame_id="base"),
            arm_mailbox=arm_mb,
            touch_mailbox=touch_mb,
            tcp_stale_s=0.30,
            max_future_skew_s=0.015,
            clock_monotonic=lambda: mono[0],
            clock_wall=lambda: wall[0],
        )
        # +5 ms future Touch stamp accepted when max_future_skew_s=0.015 (and get_fresh inherits mailbox skew!).
        t_sec = 1_700_000_000
        pose_5ms = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec, nanosec=5_000_000), frame_id="/map"),
            pose=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )
        adapter.ingest_touch_pose_msg(pose_5ms)
        self.assertIsNone(touch_mb.latched_error)
        self.assertIsNotNone(touch_mb.get_fresh(0.30))

        # +25 ms future Touch stamp rejected (> 0.015 s).
        pose_25ms = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec, nanosec=25_000_000), frame_id="/map"),
            pose=pose_5ms.pose,
        )
        adapter.ingest_touch_pose_msg(pose_25ms)
        self.assertIsNotNone(touch_mb.latched_error)

        # TCP pose with old wall-clock stamp (1.0 s old) arriving right now MUST NOT be attached as fresh!
        old_tcp = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec - 1, nanosec=0), frame_id="base"),
            pose=pose_5ms.pose,
        )
        adapter.ingest_arm_tcp_msg(old_tcp)
        joint_msg = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec, nanosec=0), frame_id="base"),
            name=list(UR_JOINT_NAMES),
            position=list(NOMINAL_DEMO_JOINTS_RAD),
            velocity=[0.0] * 6,
        )
        adapter.ingest_arm_joint_msg(joint_msg)
        self.assertIsNone(arm_mb.peek().value.tcp_pose)  # type: ignore[union-attr]

        # Future TCP stamp (> 0.015 s) latches arm_mailbox error!
        fut_tcp = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=t_sec, nanosec=30_000_000), frame_id="base"),
            pose=pose_5ms.pose,
        )
        adapter.ingest_arm_tcp_msg(fut_tcp)
        self.assertIsNotNone(arm_mb.latched_error)


if __name__ == "__main__":
    unittest.main()
