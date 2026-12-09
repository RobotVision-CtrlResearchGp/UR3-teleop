"""Hardware- and ROS-independent serialized control core and decoupled IK worker."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
import queue
import threading
import time
from typing import Any, Callable, Protocol, Sequence

from .config import ControlConfig, MappingConfig
from .kinematics import IKResult, UR3Kinematics
from .mailbox import LatestMailbox, MailboxError, SampleEnvelope, verify_envelope_fresh
from .mapping import RelativeJointMapper, RelativePose6DMapper
from .trajectory import DeadlineMissedError, FixedRatePacer, PlannedStep, SmoothTrajectoryPlanner
from .transforms import PoseSE3, finite_six


class ControlState(str, Enum):
    PAUSED = "PAUSED"
    ARMED = "ARMED"
    FAULT = "FAULT"


@dataclass(frozen=True)
class ArmFeedback:
    q: tuple[float, ...]
    qd: tuple[float, ...]
    speed_scaling: float = 1.0
    tcp_pose: PoseSE3 | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "q", finite_six(self.q, "arm_q"))
        object.__setattr__(self, "qd", finite_six(self.qd, "arm_qd"))
        if not math.isfinite(self.speed_scaling):
            raise ValueError("speed_scaling must be finite")


@dataclass(frozen=True)
class TouchInput:
    pose: PoseSE3 | None = None
    joints: tuple[float, ...] | None = None
    joint_names: tuple[str, ...] = ()
    buttons: tuple[bool, ...] = ()


@dataclass(frozen=True)
class VerifiedGoal:
    target_q: tuple[float, ...]
    target_pose: PoseSE3 | None
    touch_source_ts: float
    touch_recv_monotonic: float
    touch_seq: int
    ik_result: IKResult | None
    orientation_locked: bool
    clutch_engaged: bool
    touch_input_pose: PoseSE3 | None = None
    touch_input_joints: tuple[float, ...] | None = None


@dataclass(frozen=True)
class StateEvent:
    monotonic_s: float
    wall_s: float
    from_state: ControlState
    to_state: ControlState
    reason: str
    epoch: int


@dataclass(frozen=True)
class ServoTickReport:
    state: ControlState
    epoch: int
    committed: bool
    target_q: tuple[float, ...] | None
    candidate_q: tuple[float, ...] | None
    committed_q: tuple[float, ...] | None
    actual_q: tuple[float, ...] | None
    planned_v: tuple[float, ...] | None
    planned_a: tuple[float, ...] | None
    compute_s: float
    reason: str
    cycle_gap_s: float | None = None


class ArmControlBackend(Protocol):
    """Actuator interface owned exclusively by TeleopControlCore during active control."""

    def send_servo_j(
        self,
        q: tuple[float, ...],
        *,
        max_velocity: float,
        max_acceleration: float,
        period_s: float,
        lookahead_s: float,
        gain: int,
    ) -> bool: ...

    def stop_servo(self) -> bool: ...


class GripperControllerPort(Protocol):
    def latest_snapshot(self) -> Any: ...
    def request_stop(self) -> None: ...
    def check_health(self) -> str | None: ...
    def clear_error(self) -> None: ...


class CameraHubPort(Protocol):
    def snapshot_refs(
        self,
        stale_s: float,
        now_monotonic: float | None = None,
        now_wall: float | None = None,
    ) -> dict[str, Any]: ...
    def check_health(self) -> str | None: ...


class RecorderPort(Protocol):
    def enqueue_nowait(self, record: dict[str, Any]) -> None: ...
    def start_episode(self, metadata: dict[str, Any]) -> int: ...
    def check_health(self) -> str | None: ...


def _boundary_slide_candidates(cur_pose: PoseSE3, target_pose: PoseSE3) -> list[PoseSE3]:
    """Build up to 2 boundary-projected fallback poses so tangential XY gliding works at reach limits."""
    cx, cy, cz = cur_pose.position_m
    tx, ty, tz = target_pose.position_m
    # Never slide on single-frame teleports > 120 mm; let normal soft HOLD absorb them.
    if math.sqrt((tx - cx) ** 2 + (ty - cy) ** 2 + (tz - cz) ** 2) > 0.12:
        return []

    r_cur = math.hypot(cx, cy)
    r_tgt = math.hypot(tx, ty)
    clamped_radial = r_cur > 1e-4 and r_tgt > 1e-4 and (r_tgt > r_cur or (r_cur < 0.22 and r_tgt < r_cur))
    if clamped_radial:
        sc = r_cur / r_tgt
        sx, sy = tx * sc, ty * sc
    else:
        sx, sy = tx, ty

    candidates: list[PoseSE3] = []
    rot_changed = target_pose.quaternion_xyzw != cur_pose.quaternion_xyzw
    xy_moved = math.hypot(sx - cx, sy - cy) > 1e-4

    # 1) Radial-clamped XY with requested Z and orientation (glides along outer reach or inner column).
    if clamped_radial and (xy_moved or abs(tz - cz) > 1e-4 or rot_changed):
        candidates.append(
            PoseSE3(
                position_m=(sx, sy, tz),
                quaternion_xyzw=target_pose.quaternion_xyzw,
                frame_id=target_pose.frame_id,
            )
        )

    # 2) Radial-clamped XY with held Z and held orientation (glides XY when Z dome or wrist hits limit).
    if xy_moved and (abs(tz - cz) > 1e-4 or rot_changed or (not clamped_radial and (sx != tx or sy != ty))):
        c2 = PoseSE3(
            position_m=(sx, sy, cz),
            quaternion_xyzw=cur_pose.quaternion_xyzw,
            frame_id=target_pose.frame_id,
        )
        if not candidates or c2.position_m != candidates[0].position_m or c2.quaternion_xyzw != candidates[0].quaternion_xyzw:
            candidates.append(c2)

    return candidates


class IKGoalWorker:
    """Decoupled target mapper + coupled 6D IK solver (runs off the 125 Hz servo path).

    Supports both independent background thread execution at `ik_rate_hz` and
    deterministic `step_once()` execution for unit tests.
    """

    def __init__(
        self,
        *,
        kinematics: UR3Kinematics,
        mapping_config: MappingConfig,
        control_config: ControlConfig,
        touch_mailbox: LatestMailbox[TouchInput],
        goal_mailbox: LatestMailbox[VerifiedGoal],
        on_fault: Callable[[str], None],
        clock_monotonic: Callable[[], float] = time.monotonic,
        clock_wall: Callable[[], float] = time.time,
    ) -> None:
        self.kinematics = kinematics
        self.mapping_config = mapping_config
        self.control_config = control_config
        self.touch_mailbox = touch_mailbox
        self.goal_mailbox = goal_mailbox
        self._on_fault = on_fault
        self._clock_monotonic = clock_monotonic
        self._clock_wall = clock_wall

        self._pose_mapper = RelativePose6DMapper(mapping_config)
        self._joint_mapper = RelativeJointMapper(mapping_config.joint_scale)
        self._lock = threading.Lock()
        self._lifecycle_lock = threading.Lock()
        self._active = False
        self._generation: int = 0
        self._last_touch_seq: int | None = None
        self._q_seed: tuple[float, ...] | None = None
        self._last_measured_pose: PoseSE3 | None = None
        self._last_measured_q: tuple[float, ...] | None = None
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._run_gen: int = 0
        self._started: bool = False
        self._stopping: bool = False
        self._shutdown_error: str | None = None
        self._worker_error: str | None = None
        self._solves: int = 0

    @property
    def target_mode(self) -> str:
        return self.mapping_config.target_mode

    @property
    def orientation_locked(self) -> bool:
        with self._lock:
            return self._pose_mapper.orientation_locked if self.target_mode == "pose_6d" else False

    @property
    def clutch_engaged(self) -> bool:
        with self._lock:
            return (
                self._pose_mapper.clutch_engaged
                if self.target_mode == "pose_6d"
                else self._joint_mapper.clutch_engaged
            )

    @property
    def effective_position_scale(self) -> float:
        with self._lock:
            return (
                self._pose_mapper.last_effective_scale
                if self.target_mode == "pose_6d"
                else self.mapping_config.joint_scale
            )

    def check_health(self) -> str | None:
        with self._lifecycle_lock:
            if self._shutdown_error is not None:
                return self._shutdown_error
            if self._stopping and self._thread is not None and self._thread.is_alive():
                return "IK worker thread is still exiting"
            started = self._started
            stopping = self._stopping
            stop_set = self._stop_event.is_set()
            thread_alive = self._thread is not None and self._thread.is_alive()
        with self._lock:
            if self._worker_error is not None:
                return self._worker_error
            if started and not stopping and not stop_set and not thread_alive:
                self._worker_error = "IK worker thread died unexpectedly"
                return self._worker_error
            return None

    def clear_error(self) -> None:
        with self._lifecycle_lock:
            if self._stopping or (
                self._thread is not None and self._thread.is_alive() and self._stop_event.is_set()
            ):
                raise RuntimeError(
                    "Cannot clear IK worker error while worker thread is still alive or stop has not been finalized via stop()"
                )
            self._shutdown_error = None
        with self._lock:
            self._worker_error = None

    def establish_neutral(
        self,
        touch_env: SampleEnvelope[TouchInput],
        arm_feedback: ArmFeedback,
    ) -> dict[str, Any]:
        """Anchor mapper at first fresh Touch & measured arm pose; seed initial goal with zero jump."""
        with self._lifecycle_lock:
            if self._stopping or self._shutdown_error is not None:
                raise RuntimeError(
                    f"Cannot establish neutral while IK worker shutdown is unfinalized: {self._shutdown_error}"
                )
        with self._lock:
            self._generation += 1
            self._worker_error = None
            q_meas = arm_feedback.q
            self._q_seed = q_meas
            self._last_measured_q = q_meas
            self._last_touch_seq = touch_env.seq
            self.goal_mailbox.reset()

            if self.target_mode == "pose_6d":
                if touch_env.value.pose is None:
                    raise ValueError("pose_6d mode requires TouchInput.pose")
                robot_pose = self.kinematics.fk(q_meas, include_tcp=True)
                self._last_measured_pose = robot_pose
                anchor_pose = self._pose_mapper.establish_neutral(
                    touch_env.value.pose,
                    robot_pose,
                    source_ts=touch_env.source_ts,
                )
                goal = VerifiedGoal(
                    target_q=q_meas,
                    target_pose=anchor_pose,
                    touch_source_ts=touch_env.source_ts,
                    touch_recv_monotonic=touch_env.recv_monotonic,
                    touch_seq=touch_env.seq,
                    ik_result=None,
                    orientation_locked=False,
                    clutch_engaged=True,
                    touch_input_pose=touch_env.value.pose,
                    touch_input_joints=touch_env.value.joints,
                )
                meta = {
                    "target_mode": "pose_6d",
                    "measured_joints_rad": list(q_meas),
                    "measured_fk_pose": robot_pose.to_dict(),
                    "controller_tcp_pose": (
                        arm_feedback.tcp_pose.to_dict() if arm_feedback.tcp_pose is not None else None
                    ),
                    "anchor": self._pose_mapper.anchor_snapshot().to_dict(),  # type: ignore[union-attr]
                }
            else:
                if touch_env.value.joints is None:
                    raise ValueError("relative_joint mode requires TouchInput.joints")
                anchor_q = self._joint_mapper.establish_neutral(
                    touch_env.value.joints, q_meas, touch_env.value.joint_names
                )
                goal = VerifiedGoal(
                    target_q=anchor_q,
                    target_pose=self.kinematics.fk(anchor_q, include_tcp=True),
                    touch_source_ts=touch_env.source_ts,
                    touch_recv_monotonic=touch_env.recv_monotonic,
                    touch_seq=touch_env.seq,
                    ik_result=None,
                    orientation_locked=False,
                    clutch_engaged=True,
                    touch_input_pose=touch_env.value.pose,
                    touch_input_joints=touch_env.value.joints,
                )
                meta = {
                    "target_mode": "relative_joint",
                    "measured_joints_rad": list(q_meas),
                    "touch_joints_rad": list(touch_env.value.joints),
                    "joint_scale": self.mapping_config.joint_scale,
                }

            self.goal_mailbox.put(
                goal,
                source_ts=touch_env.source_ts,
                recv_monotonic=touch_env.recv_monotonic,
            )
            self._active = True
            return meta

    def deactivate(self) -> None:
        with self._lock:
            self._generation += 1
            self._active = False
            self._pose_mapper.reset()
            self._joint_mapper.reset()
            self._q_seed = None
            self._last_touch_seq = None

    def set_orientation_lock(
        self,
        locked: bool,
        current_touch: PoseSE3 | None = None,
        touch_env: SampleEnvelope[TouchInput] | None = None,
    ) -> PoseSE3 | None:
        with self._lock:
            if self.target_mode != "pose_6d" or not self._active:
                return None
            if touch_env is None and current_touch is None:
                touch_env = self.touch_mailbox.get_fresh(
                    self.control_config.stale_s,
                    max_future_skew_s=self.control_config.max_future_skew_s,
                )
            self._generation += 1
            pose = current_touch
            if pose is None and touch_env is not None:
                pose = touch_env.value.pose
            held = self._pose_mapper.set_orientation_lock(locked, current_touch=pose)
            if touch_env is not None and self._q_seed is not None:
                goal = VerifiedGoal(
                    target_q=self._q_seed,
                    target_pose=held,
                    touch_source_ts=touch_env.source_ts,
                    touch_recv_monotonic=touch_env.recv_monotonic,
                    touch_seq=touch_env.seq,
                    ik_result=None,
                    orientation_locked=self._pose_mapper.orientation_locked,
                    clutch_engaged=self._pose_mapper.clutch_engaged,
                    touch_input_pose=touch_env.value.pose,
                    touch_input_joints=touch_env.value.joints,
                )
                outcome = self.goal_mailbox.put(
                    goal,
                    source_ts=touch_env.source_ts,
                    recv_monotonic=touch_env.recv_monotonic,
                )
                if not outcome.accepted:
                    raise RuntimeError(f"Failed to publish orientation-lock goal: {outcome.reason}")
                if self._last_touch_seq is None or touch_env.seq >= self._last_touch_seq:
                    self._last_touch_seq = touch_env.seq
            return held

    def disengage_clutch(self) -> None:
        with self._lock:
            if not self._active:
                return
            self._generation += 1
            if self.target_mode == "pose_6d":
                self._pose_mapper.disengage_clutch()
            else:
                self._joint_mapper.disengage_clutch()

    def reanchor(
        self,
        touch_env: SampleEnvelope[TouchInput] | None = None,
        robot_q: tuple[float, ...] | None = None,
    ) -> None:
        """Re-anchor Touch and robot reference without target jump."""
        with self._lock:
            if not self._active:
                raise RuntimeError("Cannot reanchor while IKGoalWorker is inactive")
            if touch_env is None:
                touch_env = self.touch_mailbox.get_fresh(
                    self.control_config.stale_s,
                    max_future_skew_s=self.control_config.max_future_skew_s,
                )
            elif self._last_touch_seq is not None and touch_env.seq < self._last_touch_seq:
                raise RuntimeError(
                    f"Cannot reanchor with stale Touch sample seq={touch_env.seq} < last={self._last_touch_seq}"
                )
            self._generation += 1
            if self.target_mode == "pose_6d":
                if touch_env.value.pose is None:
                    raise ValueError("pose_6d reanchor requires TouchInput.pose")
                robot_pose = (
                    self.kinematics.fk(robot_q, include_tcp=True) if robot_q is not None else None
                )
                target_pose = self._pose_mapper.reanchor(
                    touch_env.value.pose,
                    robot_pose=robot_pose,
                    source_ts=touch_env.source_ts,
                )
                q_anchor = self._q_seed if robot_q is None else finite_six(robot_q)
                assert q_anchor is not None
                self._q_seed = q_anchor
                goal = VerifiedGoal(
                    target_q=q_anchor,
                    target_pose=target_pose,
                    touch_source_ts=touch_env.source_ts,
                    touch_recv_monotonic=touch_env.recv_monotonic,
                    touch_seq=touch_env.seq,
                    ik_result=None,
                    orientation_locked=self._pose_mapper.orientation_locked,
                    clutch_engaged=True,
                    touch_input_pose=touch_env.value.pose,
                    touch_input_joints=touch_env.value.joints,
                )
            else:
                if touch_env.value.joints is None:
                    raise ValueError("relative_joint reanchor requires TouchInput.joints")
                q_anchor = self._joint_mapper.reanchor(
                    touch_env.value.joints,
                    robot_joints=robot_q,
                    touch_names=touch_env.value.joint_names,
                )
                self._q_seed = q_anchor
                goal = VerifiedGoal(
                    target_q=q_anchor,
                    target_pose=self.kinematics.fk(q_anchor, include_tcp=True),
                    touch_source_ts=touch_env.source_ts,
                    touch_recv_monotonic=touch_env.recv_monotonic,
                    touch_seq=touch_env.seq,
                    ik_result=None,
                    orientation_locked=False,
                    clutch_engaged=True,
                    touch_input_pose=touch_env.value.pose,
                    touch_input_joints=touch_env.value.joints,
                )
            outcome = self.goal_mailbox.put(
                goal,
                source_ts=touch_env.source_ts,
                recv_monotonic=touch_env.recv_monotonic,
            )
            if not outcome.accepted:
                raise RuntimeError(f"Failed to publish reanchor goal: {outcome.reason}")
            self._last_touch_seq = touch_env.seq

    def step_once(self) -> bool:
        """Process latest fresh Touch input into a verified joint goal. Returns True if updated."""
        fault_to_report: str | None = None
        try:
            touch_err = self.touch_mailbox.latched_error
            if touch_err is not None:
                with self._lock:
                    if self._active:
                        self._worker_error = touch_err
                        self._active = False
                        fault_to_report = touch_err
                if fault_to_report is not None:
                    self._on_fault(fault_to_report)
                return False

            with self._lock:
                if not self._active:
                    return False
                last_seq = self._last_touch_seq

            touch_env = self.touch_mailbox.peek()
            if touch_env is None or (last_seq is not None and touch_env.seq <= last_seq):
                return False

            # Validate Touch freshness before solving IK (sample clocks after peek).
            verify_envelope_fresh(
                "touch_input",
                touch_env.source_ts,
                touch_env.recv_monotonic,
                self.control_config.stale_s,
                now_monotonic=self._clock_monotonic(),
                now_wall=self._clock_wall(),
                max_future_skew_s=self.control_config.max_future_skew_s,
            )

            # Preview target pose without mutating mapper state; solve IK OUTSIDE lock so pause/reanchor never stall.
            need_ik = False
            target_pose: PoseSE3 | None = None
            orient_locked = False
            with self._lock:
                if not self._active:
                    return False
                if self._last_touch_seq is not None and touch_env.seq <= self._last_touch_seq:
                    return False
                gen = self._generation
                seed = self._q_seed
                assert seed is not None

                if self.target_mode == "pose_6d":
                    if touch_env.value.pose is None:
                        raise ValueError("pose_6d mode received TouchInput without pose")
                    orient_locked = self._pose_mapper.orientation_locked
                    if not self._pose_mapper.clutch_engaged:
                        held_pose = self._pose_mapper.record_clutched_touch(
                            touch_env.value.pose,
                            source_ts=touch_env.source_ts,
                        )
                        goal = VerifiedGoal(
                            target_q=seed,
                            target_pose=held_pose,
                            touch_source_ts=touch_env.source_ts,
                            touch_recv_monotonic=touch_env.recv_monotonic,
                            touch_seq=touch_env.seq,
                            ik_result=None,
                            orientation_locked=orient_locked,
                            clutch_engaged=False,
                            touch_input_pose=touch_env.value.pose,
                            touch_input_joints=touch_env.value.joints,
                        )
                        self._last_touch_seq = touch_env.seq
                        self._solves += 1
                        self.goal_mailbox.put(
                            goal,
                            source_ts=touch_env.source_ts,
                            recv_monotonic=touch_env.recv_monotonic,
                        )
                        return True
                    # Pure read-only preview: mapper._last_target stays synced with _q_seed until IK commits.
                    target_pose = self._pose_mapper.preview(
                        touch_env.value.pose,
                        source_ts=touch_env.source_ts,
                    )
                    need_ik = True
                else:
                    if touch_env.value.joints is None:
                        raise ValueError("relative_joint mode received TouchInput without joints")
                    target_q = self._joint_mapper.update(
                        touch_env.value.joints, touch_env.value.joint_names
                    )
                    if not self.kinematics.within_limits(target_q):
                        fault_to_report = "relative_joint target exceeded URDF revolute joint limits"
                        self._worker_error = fault_to_report
                        self._active = False
                    else:
                        self._q_seed = target_q
                        self._last_touch_seq = touch_env.seq
                        self._solves += 1
                        goal = VerifiedGoal(
                            target_q=target_q,
                            target_pose=self.kinematics.fk(target_q, include_tcp=True),
                            touch_source_ts=touch_env.source_ts,
                            touch_recv_monotonic=touch_env.recv_monotonic,
                            touch_seq=touch_env.seq,
                            ik_result=None,
                            orientation_locked=False,
                            clutch_engaged=self._joint_mapper.clutch_engaged,
                            touch_input_pose=touch_env.value.pose,
                            touch_input_joints=touch_env.value.joints,
                        )
                        self.goal_mailbox.put(
                            goal,
                            source_ts=touch_env.source_ts,
                            recv_monotonic=touch_env.recv_monotonic,
                        )
                        return True

            if fault_to_report is not None:
                self._on_fault(fault_to_report)
                return False

            if need_ik:
                assert target_pose is not None
                resolved_pose = target_pose
                boundary_slid = False
                ik_res = self.kinematics.solve_ik(
                    target_pose=target_pose,
                    q_seed=seed,
                    pos_tol_m=self.control_config.ik_pos_tol_m,
                    rot_tol_rad=self.control_config.ik_rot_tol_rad,
                    max_iters=self.control_config.ik_max_iters,
                    min_sigma=self.control_config.ik_min_sigma,
                    max_joint_jump_rad=self.control_config.max_ik_jump_rad,
                    include_tcp=True,
                )
                if (not ik_res.converged or ik_res.q is None) and self.control_config.hold_on_ik_reject:
                    cur_pose = self.kinematics.fk(seed, include_tcp=True)
                    slide_iters = min(15, self.control_config.ik_max_iters)
                    for cand_pose in _boundary_slide_candidates(cur_pose, target_pose):
                        cand_res = self.kinematics.solve_ik(
                            target_pose=cand_pose,
                            q_seed=seed,
                            pos_tol_m=self.control_config.ik_pos_tol_m,
                            rot_tol_rad=self.control_config.ik_rot_tol_rad,
                            max_iters=slide_iters,
                            min_sigma=self.control_config.ik_min_sigma,
                            max_joint_jump_rad=self.control_config.max_ik_jump_rad,
                            include_tcp=True,
                        )
                        if cand_res.converged and cand_res.q is not None:
                            ik_res = cand_res
                            resolved_pose = cand_pose
                            boundary_slid = True
                            break
                with self._lock:
                    if not self._active or self._generation != gen:
                        # Discarded because pause/deactivate/reanchor/lock occurred during IK solve.
                        return False
                    if not ik_res.converged or ik_res.q is None:
                        if self.control_config.hold_on_ik_reject and self._q_seed is not None:
                            # Soft boundary hold with sliding re-anchor: discard out-of-reach / singular
                            # excursion so returning inward responds immediately with zero rubber-band snap.
                            if touch_env.value.pose is not None:
                                self._pose_mapper.reanchor(
                                    touch_env.value.pose,
                                    source_ts=touch_env.source_ts,
                                )
                            self._last_touch_seq = touch_env.seq
                            hold_goal = VerifiedGoal(
                                target_q=self._q_seed,
                                target_pose=self.kinematics.fk(self._q_seed, include_tcp=True),
                                touch_source_ts=touch_env.source_ts,
                                touch_recv_monotonic=touch_env.recv_monotonic,
                                touch_seq=touch_env.seq,
                                ik_result=ik_res,
                                orientation_locked=orient_locked,
                                clutch_engaged=True,
                                touch_input_pose=touch_env.value.pose,
                                touch_input_joints=touch_env.value.joints,
                            )
                            self.goal_mailbox.put(
                                hold_goal,
                                source_ts=touch_env.source_ts,
                                recv_monotonic=touch_env.recv_monotonic,
                            )
                            return True
                        fault_to_report = f"IK {ik_res.status.value}: {ik_res.reason}"
                        self._worker_error = fault_to_report
                        self._active = False
                    else:
                        assert touch_env.value.pose is not None
                        # Commit mapper state atomically alongside verified _q_seed.
                        if boundary_slid and not self.mapping_config.ballistic_scaling:
                            # In linear anchor-relative mode, drop rejected radial excursion immediately.
                            self._pose_mapper.reanchor(
                                touch_env.value.pose,
                                robot_pose=resolved_pose,
                                source_ts=touch_env.source_ts,
                            )
                        else:
                            self._pose_mapper.commit_update(
                                touch_env.value.pose,
                                resolved_pose,
                                source_ts=touch_env.source_ts,
                            )
                        self._q_seed = ik_res.q
                        self._last_touch_seq = touch_env.seq
                        self._solves += 1
                        goal = VerifiedGoal(
                            target_q=ik_res.q,
                            target_pose=resolved_pose,
                            touch_source_ts=touch_env.source_ts,
                            touch_recv_monotonic=touch_env.recv_monotonic,
                            touch_seq=touch_env.seq,
                            ik_result=ik_res,
                            orientation_locked=orient_locked,
                            clutch_engaged=True,
                            touch_input_pose=touch_env.value.pose,
                            touch_input_joints=touch_env.value.joints,
                        )
                        self.goal_mailbox.put(
                            goal,
                            source_ts=touch_env.source_ts,
                            recv_monotonic=touch_env.recv_monotonic,
                        )
                        return True

            if fault_to_report is not None:
                self._on_fault(fault_to_report)
            return False
        except MailboxError:
            # Freshness and future-timestamp faults are enforced centrally by TeleopControlCore.
            return False
        except BaseException as exc:
            reason = f"IK worker crash: {type(exc).__name__}: {exc}"
            with self._lock:
                self._worker_error = reason
                self._active = False
            self._on_fault(reason)
            return False

    def start(self) -> None:
        with self._lifecycle_lock:
            if self._stopping or (
                self._thread is not None and self._thread.is_alive() and self._stop_event.is_set()
            ):
                raise RuntimeError(
                    "Cannot restart IKGoalWorker while previous thread is still alive or exiting; "
                    "confirm termination via stop() first"
                )
            if self._shutdown_error is not None:
                raise RuntimeError(
                    f"Cannot restart IKGoalWorker while prior shutdown error is latched ({self._shutdown_error}); "
                    "finalize stop() and call clear_error() first"
                )
            if self._thread is not None and self._thread.is_alive():
                return
            self._run_gen += 1
            stop_event = threading.Event()
            self._stop_event = stop_event
            self._started = True
            self._stopping = False
            self._thread = threading.Thread(
                target=self._run_loop, args=(stop_event,), name="teleop_v2_ik", daemon=True
            )
            self._thread.start()

    def _run_loop(self, stop_event: threading.Event) -> None:
        period = 1.0 / self.control_config.ik_rate_hz
        while not stop_event.is_set():
            started = self._clock_monotonic()
            self.step_once()
            remaining = period - (self._clock_monotonic() - started)
            if remaining > 0.0:
                stop_event.wait(remaining)

    def stop(self, timeout_s: float = 2.0) -> None:
        with self._lifecycle_lock:
            gen = self._run_gen
            thread = self._thread
            stop_event = self._stop_event
            if thread is None:
                return
            self._stopping = True
            stop_event.set()

        thread.join(timeout=timeout_s)

        err_to_report: str | None = None
        with self._lifecycle_lock:
            # Generation + thread identity guard: stale stop MUST NOT clear a newer generation!
            if self._run_gen != gen or self._thread is not thread:
                return
            if thread.is_alive():
                # Retain live thread handle and latch timeout; refuse restart until confirmed dead.
                self._thread = thread
                self._stopping = True
                err_to_report = (
                    f"IK worker thread did not exit within {timeout_s:.2f}s "
                    "(underlying IK solve may be blocked); retaining thread handle"
                )
                self._shutdown_error = err_to_report
                with self._lock:
                    self._active = False
                    if self._worker_error is None:
                        self._worker_error = err_to_report
            else:
                self._thread = None
                self._started = False
                self._stopping = False

        if err_to_report is not None:
            try:
                self._on_fault(err_to_report)
            except Exception:
                pass
            raise TimeoutError(err_to_report)


class TeleopControlCore:
    """Serialized state machine & 125 Hz servo controller (zero ROS/hardware dependencies).

    Guarantees:
    - Starts PAUSED; clear_fault() transitions FAULT -> PAUSED; fresh comms never auto-arm.
    - All arm/pause/fault/servo-send/stop transitions serialized under one owner lock.
    - Pause/fault prevents any stale candidate from being sent afterward.
    - Uncommitted candidates NEVER overwrite last_committed_q or planner state.
    - Enforces 0.08 rad actual-vs-last-committed gap, 0.30 s freshness, configured round limit,
      0.1 rad/s velocity / 0.3 rad/s^2 accel / 1.0 rad/s^3 jerk via Ruckig.
    """

    def __init__(
        self,
        *,
        control_config: ControlConfig,
        mapping_config: MappingConfig,
        kinematics: UR3Kinematics,
        arm_backend: ArmControlBackend,
        arm_mailbox: LatestMailbox[ArmFeedback],
        touch_mailbox: LatestMailbox[TouchInput],
        gripper_port: GripperControllerPort | None = None,
        camera_hub: CameraHubPort | None = None,
        recorder: RecorderPort | None = None,
        publication: Any = None,
        state_publisher: Any = None,
        capture_on_arm: bool = True,
        enforce_tracking_gap: bool = True,
        clock_monotonic: Callable[[], float] = time.monotonic,
        clock_wall: Callable[[], float] = time.time,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> None:
        control_config.validate()
        mapping_config.validate()
        self.control_config = control_config
        self.mapping_config = mapping_config
        self.kinematics = kinematics
        self.arm_backend = arm_backend
        self.arm_mailbox = arm_mailbox
        self.touch_mailbox = touch_mailbox
        self.gripper_port = gripper_port
        self.camera_hub = camera_hub
        self.recorder = recorder
        self.publication = publication
        self.state_publisher = state_publisher
        self._capture_on_arm = bool(capture_on_arm)
        self._capture_enabled = bool(capture_on_arm)
        self._capture_segment = 0
        self.enforce_tracking_gap = bool(enforce_tracking_gap)
        self._clock_monotonic = clock_monotonic
        self._clock_wall = clock_wall
        self._sleep_fn = sleep_fn

        self.goal_mailbox: LatestMailbox[VerifiedGoal] = LatestMailbox(
            "verified_goal",
            fault_on_regression=False,
            allow_duplicate_source_ts=True,
            max_future_skew_s=control_config.max_future_skew_s,
            clock_monotonic=clock_monotonic,
            clock_wall=clock_wall,
        )
        self.ik_worker = IKGoalWorker(
            kinematics=kinematics,
            mapping_config=mapping_config,
            control_config=control_config,
            touch_mailbox=touch_mailbox,
            goal_mailbox=self.goal_mailbox,
            on_fault=self.request_fault,
            clock_monotonic=clock_monotonic,
            clock_wall=clock_wall,
        )

        # Single actuator & state-machine owner lock.
        self._owner_lock = threading.RLock()
        self._stop_req_lock = threading.Lock()
        self._pending_stop: tuple[ControlState, str] | None = None

        self._state: ControlState = ControlState.PAUSED
        self._epoch: int = 0
        self._pause_reason: str = "startup_paused"
        self._fault_reason: str | None = None
        self._events: list[StateEvent] = []

        self._planner: SmoothTrajectoryPlanner | None = None
        self._last_committed_q: tuple[float, ...] | None = None
        self._armed_at_mono: float | None = None
        self._last_record_mono: float = -math.inf
        self._attempted_send: bool = False
        self._committed_ticks: int = 0
        self._recorded_frames: int = 0
        self._episode_frame: int = 0
        self._episode_index: int = -1
        self._stop_errors: list[str] = []
        self._stop_unconfirmed: bool = False
        self._arm_stop_unconfirmed: bool = False
        self._gripper_stop_unconfirmed: bool = False
        self._gripper_stop_pending: bool = False
        self._gripper_stop_required_seq: int = 0
        self._stop_unconfirmed_reason: str | None = None
        self._pacer = FixedRatePacer(
            control_config.period_s,
            control_config.max_lateness_s,
            clock_monotonic=clock_monotonic,
            sleep_fn=sleep_fn,
        )

    @property
    def state(self) -> ControlState:
        with self._owner_lock:
            self._sync_gripper_stop_state_locked()
            return self._state

    def session_status(self) -> dict[str, Any]:
        """One consistent, lightweight state snapshot for the background publisher."""
        with self._owner_lock:
            self._sync_gripper_stop_state_locked()
            return dict(state=self._state.value, epoch=self._epoch, fault_reason=self._fault_reason,
                        pause_reason=self._pause_reason, stop_unconfirmed=self._stop_unconfirmed,
                        recording_available=self.control_config.recording_enabled and self.recorder is not None,
                        capturing=self._state == ControlState.ARMED and self._capture_enabled
                                  and self.control_config.recording_enabled and self.recorder is not None,
                        capture_segment=self._capture_segment, episode=self._episode_index,
                        committed_ticks=self._committed_ticks, enqueued_frames=self._recorded_frames)

    def set_capture_enabled(self, enabled: bool) -> None:
        """Capture toggle only: never arms, reconnects, changes targets, or clears faults.

        A new segment stays in the current episode. No metadata/disk I/O occurs here.
        Stopping capture does not stop motion; request_pause is a separate action.
        """
        with self._owner_lock:
            if enabled:
                if self._state != ControlState.ARMED:
                    raise RuntimeError("Capture start requires an already ARMED local operator session")
                if not self.control_config.recording_enabled or self.recorder is None:
                    raise RuntimeError("Recording is disabled for this process")
                self._check_subsystems_healthy_locked()
                if not self._capture_enabled:
                    self._capture_segment += 1
            self._capture_enabled = bool(enabled)

    def latch_external_arm_stop_failure(self, reason: str) -> None:
        """Latch a ready-pose stop failure without issuing a second motion/stop attempt."""
        with self._owner_lock:
            self._arm_stop_unconfirmed = True
            self._stop_unconfirmed = True
            if reason not in self._stop_errors:
                self._stop_errors.append(reason)
            self._stop_unconfirmed_reason = reason
            self._escalate_stop_unconfirmed_locked(reason)

    @property
    def epoch(self) -> int:
        with self._owner_lock:
            self._sync_gripper_stop_state_locked()
            return self._epoch

    @property
    def pause_reason(self) -> str:
        with self._owner_lock:
            self._sync_gripper_stop_state_locked()
            return self._pause_reason

    @property
    def fault_reason(self) -> str | None:
        with self._owner_lock:
            self._sync_gripper_stop_state_locked()
            return self._fault_reason

    @property
    def last_committed_q(self) -> tuple[float, ...] | None:
        with self._owner_lock:
            return self._last_committed_q

    @property
    def committed_ticks(self) -> int:
        with self._owner_lock:
            return self._committed_ticks

    @property
    def recorded_frames(self) -> int:
        with self._owner_lock:
            return self._recorded_frames

    @property
    def events(self) -> tuple[StateEvent, ...]:
        with self._owner_lock:
            self._sync_gripper_stop_state_locked()
            return tuple(self._events)

    @property
    def stop_errors(self) -> tuple[str, ...]:
        with self._owner_lock:
            self._sync_gripper_stop_state_locked()
            return tuple(self._stop_errors)

    @property
    def stop_unconfirmed(self) -> bool:
        with self._owner_lock:
            self._sync_gripper_stop_state_locked()
            return self._stop_unconfirmed

    @property
    def gripper_stop_pending(self) -> bool:
        with self._owner_lock:
            self._sync_gripper_stop_state_locked()
            return self._gripper_stop_pending

    @property
    def stop_unconfirmed_reason(self) -> str | None:
        with self._owner_lock:
            self._sync_gripper_stop_state_locked()
            return self._stop_unconfirmed_reason

    def _record_transition(self, target_state: ControlState, reason: str) -> None:
        prev = self._state
        self._state = target_state
        self._epoch += 1
        if target_state == ControlState.PAUSED:
            self._pause_reason = reason
        elif target_state == ControlState.FAULT:
            self._pause_reason = reason
            if self._fault_reason is None:
                self._fault_reason = reason
        else:
            self._pause_reason = ""
        self._events.append(
            StateEvent(
                monotonic_s=self._clock_monotonic(),
                wall_s=self._clock_wall(),
                from_state=prev,
                to_state=target_state,
                reason=reason,
                epoch=self._epoch,
            )
        )

    def _escalate_stop_unconfirmed_locked(self, reason_detail: str) -> None:
        """Escalate/latch an unconfirmed stop into FAULT regardless of whether core is PAUSED or FAULT."""
        stop_fault = f"Stop unconfirmed: {reason_detail}"
        self.ik_worker.deactivate()
        self._planner = None
        self._armed_at_mono = None
        if self._state != ControlState.FAULT:
            self._record_transition(ControlState.FAULT, stop_fault)
        else:
            if self._fault_reason is None:
                self._fault_reason = stop_fault
            elif stop_fault not in self._fault_reason:
                self._fault_reason = f"{self._fault_reason} | {stop_fault}"
            self._pause_reason = self._fault_reason
            self._epoch += 1
            self._events.append(
                StateEvent(
                    monotonic_s=self._clock_monotonic(),
                    wall_s=self._clock_wall(),
                    from_state=ControlState.FAULT,
                    to_state=ControlState.FAULT,
                    reason=stop_fault,
                    epoch=self._epoch,
                )
            )

    def _sync_gripper_stop_state_locked(self) -> None:
        """Reconcile async USB gripper stop generation outcome while holding self._owner_lock.

        - Updates execution progress (`_gripper_stop_pending`, `_gripper_stop_required_seq`).
        - Late async stop-write failures always latch `_gripper_stop_unconfirmed` / `_stop_unconfirmed`
          and escalate to FAULT (even if already PAUSED or FAULT).
        - Software ACK NEVER auto-clears an already-latched `_stop_unconfirmed` /
          `_gripper_stop_unconfirmed` failure or timeout; only a fully completed
          `confirm_stop_and_clear_fault()` may clear that explicit-recovery latch.
        """
        if self.gripper_port is None or self._gripper_stop_required_seq <= 0:
            self._gripper_stop_pending = False
            return
        stop_status_fn = getattr(self.gripper_port, "stop_status", None)
        if stop_status_fn is None:
            self._gripper_stop_pending = False
            return
        st = stop_status_fn(self._gripper_stop_required_seq)
        if st.confirmed:
            self._gripper_stop_required_seq = 0
            self._gripper_stop_pending = False
            return
        if st.failed:
            self._gripper_stop_pending = False
            msg = f"gripper stop error: {st.error or f'seq={st.requested_seq} failed'}"
            newly_latched = (not self._gripper_stop_unconfirmed) or (msg not in self._stop_errors)
            if msg not in self._stop_errors:
                self._stop_errors.append(msg)
            self._gripper_stop_unconfirmed = True
            self._stop_unconfirmed = True
            if self._stop_unconfirmed_reason is None:
                self._stop_unconfirmed_reason = msg
            elif msg not in self._stop_unconfirmed_reason:
                self._stop_unconfirmed_reason = f"{self._stop_unconfirmed_reason}; {msg}"
            if newly_latched or self._state != ControlState.FAULT:
                self._escalate_stop_unconfirmed_locked(msg)
            return
        # Stop request is still queued / in-flight on the sole USB owner thread.
        self._gripper_stop_pending = True

    def _execute_stop_actuators(
        self,
        *,
        wait_gripper_timeout_s: float | None = None,
        allow_gripper_recovery_attempt: bool = False,
    ) -> list[str]:
        """Execute one bounded stop attempt while holding self._owner_lock.

        - Normal pause/fault path (`wait_gripper_timeout_s=None`) is strictly non-blocking:
          never runs USB I/O on the servo thread, records monotonic gripper `stop_seq`, and
          distinguishes queued/pending vs actually executed/confirmed vs failed.
        - Explicit recovery path (`wait_gripper_timeout_s` set) performs at most ONE bounded
          stop attempt and waits up to `wait_gripper_timeout_s` for actual USB confirmation.
        - Never clears an already-latched `_stop_unconfirmed` flag; only full completion of
          `confirm_stop_and_clear_fault()` clears the explicit-recovery latch.
        """
        failed: list[str] = []
        if self._attempted_send or self._arm_stop_unconfirmed:
            try:
                ok = self.arm_backend.stop_servo()
                if ok is True or (bool(ok) and ok is not False):
                    self._attempted_send = False
                    self._arm_stop_unconfirmed = False
                else:
                    msg = "arm stop_servo returned False"
                    self._stop_errors.append(msg)
                    failed.append(msg)
                    self._attempted_send = True
                    self._arm_stop_unconfirmed = True
            except Exception as exc:
                msg = f"arm stop_servo error: {type(exc).__name__}: {exc}"
                self._stop_errors.append(msg)
                failed.append(msg)
                self._attempted_send = True
                self._arm_stop_unconfirmed = True

        if self.gripper_port is not None:
            stop_status_fn = getattr(self.gripper_port, "stop_status", None)
            wait_stop_fn = getattr(self.gripper_port, "wait_stop_confirmed", None)
            if stop_status_fn is None or wait_stop_fn is None:
                # Synchronous/minimal GripperControllerPort mock.
                try:
                    self.gripper_port.request_stop()
                    self._gripper_stop_unconfirmed = False
                    self._gripper_stop_pending = False
                    self._gripper_stop_required_seq = 0
                except Exception as exc:
                    msg = f"gripper stop error: {type(exc).__name__}: {exc}"
                    self._stop_errors.append(msg)
                    failed.append(msg)
                    self._gripper_stop_unconfirmed = True
                    self._gripper_stop_pending = False
            elif wait_gripper_timeout_s is None:
                # Non-blocking stop request on pause/fault path: enqueue & record required_seq.
                try:
                    seq = self.gripper_port.request_stop()
                    if isinstance(seq, int) and seq > 0:
                        self._gripper_stop_required_seq = max(self._gripper_stop_required_seq, seq)
                    st = stop_status_fn(self._gripper_stop_required_seq)
                    if st.confirmed:
                        self._gripper_stop_required_seq = 0
                        self._gripper_stop_pending = False
                    elif st.failed:
                        msg = f"gripper stop error: {st.error or f'seq={st.requested_seq} failed'}"
                        self._stop_errors.append(msg)
                        failed.append(msg)
                        self._gripper_stop_unconfirmed = True
                        self._gripper_stop_pending = False
                    else:
                        # Pending async execution on USB thread; NOT yet confirmed!
                        self._gripper_stop_pending = True
                except Exception as exc:
                    msg = f"gripper stop error: {type(exc).__name__}: {exc}"
                    self._stop_errors.append(msg)
                    failed.append(msg)
                    self._gripper_stop_unconfirmed = True
                    self._gripper_stop_pending = False
                    latest_seq = getattr(self.gripper_port, "_stop_seq", 0)
                    self._gripper_stop_required_seq = max(self._gripper_stop_required_seq, int(latest_seq), 1)
            else:
                # Explicit bounded recovery path: confirm existing or issue at most ONE bounded stop attempt.
                try:
                    req_arg = self._gripper_stop_required_seq if self._gripper_stop_required_seq > 0 else None
                    st = stop_status_fn(req_arg)
                    if st.confirmed and st.requested_seq > 0:
                        self._gripper_stop_required_seq = 0
                        self._gripper_stop_pending = False
                        self._gripper_stop_unconfirmed = False
                    else:
                        if not st.pending:
                            seq = self.gripper_port.request_stop(
                                allow_recovery_attempt=allow_gripper_recovery_attempt
                            )
                            if isinstance(seq, int) and seq > 0:
                                self._gripper_stop_required_seq = max(self._gripper_stop_required_seq, seq)
                        st = wait_stop_fn(self._gripper_stop_required_seq, timeout_s=wait_gripper_timeout_s)
                        if st.confirmed:
                            self._gripper_stop_required_seq = 0
                            self._gripper_stop_pending = False
                            self._gripper_stop_unconfirmed = False
                        else:
                            detail = (
                                st.error
                                or f"USB gripper stop seq={st.requested_seq} not confirmed within {wait_gripper_timeout_s:.2f}s"
                            )
                            msg = f"gripper stop error: {detail}"
                            self._stop_errors.append(msg)
                            failed.append(msg)
                            self._gripper_stop_unconfirmed = True
                            self._gripper_stop_pending = st.pending
                except Exception as exc:
                    msg = f"gripper stop error: {type(exc).__name__}: {exc}"
                    self._stop_errors.append(msg)
                    failed.append(msg)
                    self._gripper_stop_unconfirmed = True
                    self._gripper_stop_pending = False
                    latest_seq = getattr(self.gripper_port, "_stop_seq", 0)
                    self._gripper_stop_required_seq = max(self._gripper_stop_required_seq, int(latest_seq), 1)

        if failed:
            self._stop_unconfirmed = True
            self._stop_unconfirmed_reason = "; ".join(failed)
        elif self._arm_stop_unconfirmed or self._gripper_stop_unconfirmed:
            self._stop_unconfirmed = True
        return failed

    def _apply_pending_stop_locked(self) -> bool:
        """Must be called while holding self._owner_lock."""
        self._sync_gripper_stop_state_locked()
        with self._stop_req_lock:
            pending = self._pending_stop
            self._pending_stop = None
        if pending is None:
            return False
        target_state, reason = pending
        self._transition_stop_locked(target_state, reason)
        return True

    def _transition_stop_locked(self, target_state: ControlState, reason: str) -> None:
        """Serialized stop transition under self._owner_lock (never recurses on stop failure)."""
        self._sync_gripper_stop_state_locked()
        was_armed = self._state == ControlState.ARMED
        if target_state == ControlState.FAULT:
            if self._state == ControlState.FAULT and self._fault_reason is not None:
                return
            self._record_transition(ControlState.FAULT, reason)
        else:
            if self._state == ControlState.FAULT:
                # Never overwrite a latched FAULT with a plain PAUSE.
                return
            if (
                self._state == ControlState.PAUSED
                and self._pause_reason == reason
                and not self._stop_unconfirmed
                and not self._gripper_stop_pending
            ):
                return
            self._record_transition(ControlState.PAUSED, reason)

        self.ik_worker.deactivate()
        self._planner = None
        self._armed_at_mono = None
        if was_armed or self._attempted_send or self._stop_unconfirmed:
            failed = self._execute_stop_actuators()
            if failed:
                self._escalate_stop_unconfirmed_locked("; ".join(failed))
        if self.state_publisher is not None:
            self.state_publisher.offer_nowait(
                {
                    "state": self._state.value,
                    "episode": self._episode_index,
                    "epoch": self._epoch,
                    "record_unix": self._clock_wall(),
                    "record_monotonic": self._clock_monotonic(),
                    "reason": reason,
                }
            )

    def request_pause(self, reason: str) -> None:
        """Thread-safe serialized pause request (cannot race with send_servo_j)."""
        with self._stop_req_lock:
            if self._pending_stop is None:
                self._pending_stop = (ControlState.PAUSED, reason)
        with self._owner_lock:
            self._apply_pending_stop_locked()

    def request_fault(self, reason: str) -> None:
        """Thread-safe serialized fault latch request (cannot race with send_servo_j)."""
        with self._stop_req_lock:
            # Fault takes precedence over plain pause.
            if self._pending_stop is None or self._pending_stop[0] != ControlState.FAULT:
                self._pending_stop = (ControlState.FAULT, reason)
        with self._owner_lock:
            self._apply_pending_stop_locked()

    def clear_fault(self, reason: str = "operator_clear_fault") -> None:
        """Clear ordinary latched fault and return to PAUSED (NEVER auto-arms).

        Refuses to bypass an unconfirmed or pending actuator stop, an unfinalized/alive
        worker thread, or a concurrent new mailbox error; use explicit
        `confirm_stop_and_clear_fault()` for unconfirmed stop recovery.
        """
        with self._owner_lock:
            self._apply_pending_stop_locked()
            self._sync_gripper_stop_state_locked()
            if self._stop_unconfirmed or self._arm_stop_unconfirmed or self._gripper_stop_unconfirmed:
                raise RuntimeError(
                    f"Cannot clear fault while actuator stop is unconfirmed ({self._stop_unconfirmed_reason}); "
                    "verify physical standstill and call confirm_stop_and_clear_fault(physical_standstill_verified=True)"
                )
            if self._gripper_stop_pending:
                raise RuntimeError(
                    f"Cannot clear fault while USB gripper stop seq={self._gripper_stop_required_seq} "
                    "is still pending execution/confirmation"
                )
            if self._state != ControlState.FAULT:
                return
            arm_err_gen = self.arm_mailbox.error_gen
            touch_err_gen = self.touch_mailbox.error_gen
            goal_err_gen = self.goal_mailbox.error_gen
            # Clear worker errors first; if a timed-out worker thread is still alive, this raises
            # and preserves FAULT rather than masking it.
            self.ik_worker.clear_error()
            if self.gripper_port is not None:
                self.gripper_port.clear_error()
            if not self.arm_mailbox.clear_error_if_gen(arm_err_gen):
                raise RuntimeError(
                    f"New arm feedback error occurred during clear_fault: {self.arm_mailbox.latched_error}"
                )
            if not self.touch_mailbox.clear_error_if_gen(touch_err_gen):
                raise RuntimeError(
                    f"New touch input error occurred during clear_fault: {self.touch_mailbox.latched_error}"
                )
            if not self.goal_mailbox.clear_error_if_gen(goal_err_gen):
                raise RuntimeError(
                    f"New goal mailbox error occurred during clear_fault: {self.goal_mailbox.latched_error}"
                )
            self._fault_reason = None
            self._record_transition(ControlState.PAUSED, reason)

    def confirm_stop_and_clear_fault(
        self,
        *,
        physical_standstill_verified: bool = False,
        reason: str = "operator_confirmed_stop_recovery",
        gripper_stop_wait_s: float = 0.5,
    ) -> dict[str, Any]:
        """Explicit, bounded recovery path for unconfirmed stop faults -> PAUSED (never ARMED).

        Distinguishes software stop acknowledgment from physical standstill:
        1. Requires explicit `physical_standstill_verified=True` from operator/site check.
        2. Performs at most ONE bounded stop confirmation attempt for any unconfirmed/pending
           actuator (including bounded wait for async USB gripper stop execution).
        3. Captures mailbox error generations and requires fresh measured arm feedback received
           strictly AFTER the latest arm mailbox error confirming stationary velocity
           (`max |qd| <= stationary_vel_rad_s`).
        4. Atomically compare-and-clears mailbox errors by error generation so any new error
           arriving concurrently during recovery is preserved and aborts recovery.
        5. Transitions FAULT -> PAUSED only; caller must still explicitly `arm()`.
        """
        with self._owner_lock:
            self._apply_pending_stop_locked()
            self._sync_gripper_stop_state_locked()
            if physical_standstill_verified is not True:
                raise ValueError(
                    "Explicit physical_standstill_verified=True is required to clear an unconfirmed stop; "
                    "software stop acknowledgment alone does not prove physical standstill"
                )
            if (
                self._attempted_send
                or self._arm_stop_unconfirmed
                or self._gripper_stop_unconfirmed
                or self._gripper_stop_pending
                or self._gripper_stop_required_seq > 0
            ):
                failed = self._execute_stop_actuators(
                    wait_gripper_timeout_s=gripper_stop_wait_s,
                    allow_gripper_recovery_attempt=True,
                )
                if failed:
                    detail = "; ".join(failed)
                    self._escalate_stop_unconfirmed_locked(detail)
                    raise RuntimeError(
                        f"Stop recovery failed on bounded software stop attempt: {detail}"
                    )

            # Capture error generations BEFORE recovery snapshot so any new error arriving
            # during/after snapshot is preserved and rejects this stale recovery via compare-and-clear.
            arm_err_gen = self.arm_mailbox.error_gen
            touch_err_gen = self.touch_mailbox.error_gen
            goal_err_gen = self.goal_mailbox.error_gen

            try:
                arm_env = self.arm_mailbox.get_fresh_for_recovery(
                    self.control_config.stale_s,
                    max_future_skew_s=self.control_config.max_future_skew_s,
                )
            except Exception as exc:
                self._stop_unconfirmed = True
                self._stop_unconfirmed_reason = f"Fresh arm feedback required for stop recovery: {exc}"
                if self._state != ControlState.FAULT:
                    self._escalate_stop_unconfirmed_locked(self._stop_unconfirmed_reason)
                raise RuntimeError(self._stop_unconfirmed_reason) from exc

            max_qd = max(abs(v) for v in arm_env.value.qd)
            if max_qd > self.control_config.stationary_vel_rad_s:
                self._stop_unconfirmed = True
                self._stop_unconfirmed_reason = (
                    f"Measured arm velocity not stationary during stop recovery "
                    f"(max |qd|={max_qd:.4f} > {self.control_config.stationary_vel_rad_s:.4f} rad/s)"
                )
                if self._state != ControlState.FAULT:
                    self._escalate_stop_unconfirmed_locked(self._stop_unconfirmed_reason)
                raise RuntimeError(self._stop_unconfirmed_reason)

            # Clear worker errors first; still fails closed if any worker thread is stuck alive.
            self.ik_worker.clear_error()
            if self.gripper_port is not None:
                self.gripper_port.clear_error()

            # Atomic compare-and-clear by error generation: a concurrent new mailbox error MUST NOT be erased!
            if not self.arm_mailbox.clear_error_if_gen(arm_err_gen):
                self._stop_unconfirmed = True
                self._stop_unconfirmed_reason = (
                    f"New arm feedback error occurred during stop recovery: {self.arm_mailbox.latched_error}"
                )
                if self._state != ControlState.FAULT:
                    self._escalate_stop_unconfirmed_locked(self._stop_unconfirmed_reason)
                raise RuntimeError(self._stop_unconfirmed_reason)
            if not self.touch_mailbox.clear_error_if_gen(touch_err_gen):
                self._stop_unconfirmed = True
                self._stop_unconfirmed_reason = (
                    f"New touch input error occurred during stop recovery: {self.touch_mailbox.latched_error}"
                )
                if self._state != ControlState.FAULT:
                    self._escalate_stop_unconfirmed_locked(self._stop_unconfirmed_reason)
                raise RuntimeError(self._stop_unconfirmed_reason)
            if not self.goal_mailbox.clear_error_if_gen(goal_err_gen):
                self._stop_unconfirmed = True
                self._stop_unconfirmed_reason = (
                    f"New goal mailbox error occurred during stop recovery: {self.goal_mailbox.latched_error}"
                )
                if self._state != ControlState.FAULT:
                    self._escalate_stop_unconfirmed_locked(self._stop_unconfirmed_reason)
                raise RuntimeError(self._stop_unconfirmed_reason)

            self._stop_unconfirmed = False
            self._arm_stop_unconfirmed = False
            self._gripper_stop_unconfirmed = False
            self._gripper_stop_pending = False
            self._gripper_stop_required_seq = 0
            self._stop_unconfirmed_reason = None
            self._fault_reason = None
            self._record_transition(ControlState.PAUSED, reason)
            return {
                "state": self._state.value,
                "software_stop_acknowledged": True,
                "measured_feedback_stationary": True,
                "physical_standstill_verified": True,
                "measured_max_qd_rad_s": max_qd,
            }

    def arm(self, episode_extra_metadata: dict[str, Any] | None = None) -> dict[str, Any]:
        """Explicitly transition PAUSED -> ARMED and establish neutral from measured pose."""
        with self._owner_lock:
            self._apply_pending_stop_locked()
            self._sync_gripper_stop_state_locked()
            if self._stop_unconfirmed or self._arm_stop_unconfirmed or self._gripper_stop_unconfirmed:
                raise RuntimeError(
                    f"Cannot arm while actuator stop is unconfirmed: {self._stop_unconfirmed_reason}"
                )
            if self._gripper_stop_pending:
                raise RuntimeError(
                    f"Cannot arm while USB gripper stop seq={self._gripper_stop_required_seq} "
                    "is still pending execution/confirmation"
                )
            if self._state == ControlState.FAULT:
                raise RuntimeError(f"Cannot arm while FAULT is latched: {self._fault_reason}")
            if self._state == ControlState.ARMED:
                raise RuntimeError("Controller is already ARMED")

            # Verify external workers are healthy before arming.
            self._check_subsystems_healthy_locked()

            arm_env = self.arm_mailbox.get_fresh(
                self.control_config.stale_s,
                max_future_skew_s=self.control_config.max_future_skew_s,
            )
            touch_env = self.touch_mailbox.get_fresh(
                self.control_config.stale_s,
                max_future_skew_s=self.control_config.max_future_skew_s,
            )
            if max(abs(v) for v in arm_env.value.qd) > self.control_config.stationary_vel_rad_s:
                raise RuntimeError(
                    f"Robot is not stationary at arming (max |qd|={max(abs(v) for v in arm_env.value.qd):.4f} rad/s)"
                )
            if not 0.0 < arm_env.value.speed_scaling <= 1.0:
                raise RuntimeError(f"Invalid controller speed_scaling={arm_env.value.speed_scaling}")
            if not self.kinematics.within_limits(arm_env.value.q):
                raise RuntimeError("Measured arm joint state violates URDF revolute joint limits")

            if self.control_config.gripper_enabled and self.gripper_port is not None:
                snap = self.gripper_port.latest_snapshot()
                snap_now_m = self._clock_monotonic()
                if snap is None or not snap.ready:
                    raise RuntimeError("USB gripper not ready at arming; no automatic activation sent")
                if not 0.0 <= snap_now_m - snap.observed_monotonic < self.control_config.stale_s:
                    raise RuntimeError("USB gripper status stale at arming")

            if self.control_config.recording_enabled and self.recorder is not None and self.camera_hub is not None:
                # Verify initial fresh camera frames exist BEFORE arming and sending any servo command.
                self.camera_hub.snapshot_refs(self.control_config.stale_s)

            now_m = self._clock_monotonic()
            now_w = self._clock_wall()
            prev_last_committed = self._last_committed_q
            neutral_meta = self.ik_worker.establish_neutral(touch_env, arm_env.value)
            try:
                self._planner = SmoothTrajectoryPlanner(arm_env.value.q, self.control_config)
                self._last_committed_q = arm_env.value.q
                self._armed_at_mono = now_m
                self._last_record_mono = -math.inf
                self._attempted_send = False
                self._episode_frame = 0
                self._capture_enabled = self._capture_on_arm
                self._capture_segment = 0
                self._pacer.reset()

                episode_meta = {
                    "armed_unix": now_w,
                    "armed_monotonic": now_m,
                    "control_config": self.control_config.to_dict(),
                    "mapping_config": {
                        "target_mode": self.mapping_config.target_mode,
                        "position_scale": self.mapping_config.position_scale,
                        "ballistic_scaling": self.mapping_config.ballistic_scaling,
                        "min_position_scale": self.mapping_config.min_position_scale,
                        "max_position_scale": self.mapping_config.max_position_scale,
                        "ballistic_low_speed_m_s": self.mapping_config.ballistic_low_speed_m_s,
                        "ballistic_high_speed_m_s": self.mapping_config.ballistic_high_speed_m_s,
                        "ballistic_z_linear_scale": self.mapping_config.ballistic_z_linear_scale,
                        "joint_scale": self.mapping_config.joint_scale,
                        "r_align": [list(row) for row in self.mapping_config.r_align],
                        "touch_rot_basis": [list(row) for row in self.mapping_config.touch_rot_basis],
                        "touch_pose_frame_id": self.mapping_config.touch_pose_frame_id,
                        "ur_tcp_frame_id": self.mapping_config.ur_tcp_frame_id,
                        "alignment_calibrated": self.mapping_config.alignment_calibrated,
                        "alignment_source": self.mapping_config.alignment_source,
                        "touch_rot_basis_calibrated": self.mapping_config.touch_rot_basis_calibrated,
                        "touch_rot_basis_source": self.mapping_config.touch_rot_basis_source,
                    },
                    "tcp_offset": {
                        "xyz": list(self.kinematics.tcp_offset.xyz),
                        "rpy": list(self.kinematics.tcp_offset.rpy),
                        "calibrated": self.kinematics.tcp_offset.calibrated,
                        "source": self.kinematics.tcp_offset.source,
                    },
                    "neutral": neutral_meta,
                }
                if episode_extra_metadata:
                    episode_meta["extra"] = episode_extra_metadata

                if self.control_config.recording_enabled and self.recorder is not None:
                    self._episode_index = self.recorder.start_episode(episode_meta)
                else:
                    self._episode_index += 1
            except BaseException:
                # Roll back partial arming state so IK worker is never left active while core stays PAUSED.
                self.ik_worker.deactivate()
                self._planner = None
                self._last_committed_q = prev_last_committed
                self._armed_at_mono = None
                self._attempted_send = False
                raise

            self._record_transition(ControlState.ARMED, "operator_armed_neutral_established")
            return episode_meta

    def set_orientation_lock(self, locked: bool) -> PoseSE3 | None:
        with self._owner_lock:
            if self._state != ControlState.ARMED:
                raise RuntimeError("Cannot toggle orientation lock unless ARMED")
            return self.ik_worker.set_orientation_lock(locked)

    def disengage_clutch(self) -> None:
        with self._owner_lock:
            if self._state != ControlState.ARMED:
                raise RuntimeError("Cannot disengage clutch unless ARMED")
            self.ik_worker.disengage_clutch()

    def reanchor(self, use_measured_robot: bool = False) -> None:
        with self._owner_lock:
            if self._state != ControlState.ARMED:
                raise RuntimeError("Cannot reanchor unless ARMED")
            robot_q: tuple[float, ...] | None = None
            if use_measured_robot:
                arm_env = self.arm_mailbox.get_fresh(
                    self.control_config.stale_s,
                    max_future_skew_s=self.control_config.max_future_skew_s,
                )
                robot_q = arm_env.value.q
            self.ik_worker.reanchor(robot_q=robot_q)

    def _check_subsystems_healthy_locked(self) -> None:
        for mb in (self.arm_mailbox, self.touch_mailbox, self.goal_mailbox):
            mb_err = mb.latched_error
            if mb_err is not None:
                raise MailboxError(f"{mb.name}: latched reader error: {mb_err}")
        ik_err = self.ik_worker.check_health()
        if ik_err is not None:
            raise RuntimeError(f"IK worker error: {ik_err}")
        if self.gripper_port is not None:
            g_err = self.gripper_port.check_health()
            if g_err is not None:
                raise RuntimeError(f"Gripper worker error: {g_err}")
        if self.camera_hub is not None:
            c_err = self.camera_hub.check_health()
            if c_err is not None:
                raise RuntimeError(f"Camera worker error: {c_err}")
        if self.recorder is not None:
            r_err = self.recorder.check_health()
            if r_err is not None:
                raise RuntimeError(f"Recorder worker error: {r_err}")

    def step_once(self, *, use_pacer: bool = False) -> ServoTickReport:
        """Execute one deterministic 125 Hz servo cycle (single servo-thread caller)."""
        # Quick pre-check before pacing so calling step_once(use_pacer=True) while PAUSED/FAULT
        # never triggers a spurious DeadlineMissedError.
        with self._owner_lock:
            self._apply_pending_stop_locked()
            if self._state != ControlState.ARMED:
                return ServoTickReport(
                    state=self._state,
                    epoch=self._epoch,
                    committed=False,
                    target_q=None,
                    candidate_q=None,
                    committed_q=self._last_committed_q,
                    actual_q=None,
                    planned_v=None,
                    planned_a=None,
                    compute_s=0.0,
                    reason=self._fault_reason or self._pause_reason,
                    cycle_gap_s=None,
                )

        cycle_gap: float | None = None
        if use_pacer:
            try:
                cycle_start, cycle_gap = self._pacer.wait_next()
            except DeadlineMissedError as exc:
                self.request_fault(str(exc))
                return ServoTickReport(
                    state=self.state,
                    epoch=self.epoch,
                    committed=False,
                    target_q=None,
                    candidate_q=None,
                    committed_q=self.last_committed_q,
                    actual_q=None,
                    planned_v=None,
                    planned_a=None,
                    compute_s=0.0,
                    reason=str(exc),
                    cycle_gap_s=cycle_gap,
                )
        else:
            cycle_start = self._clock_monotonic()

        with self._owner_lock:
            self._apply_pending_stop_locked()
            if self._state != ControlState.ARMED:
                return ServoTickReport(
                    state=self._state,
                    epoch=self._epoch,
                    committed=False,
                    target_q=None,
                    candidate_q=None,
                    committed_q=self._last_committed_q,
                    actual_q=None,
                    planned_v=None,
                    planned_a=None,
                    compute_s=self._clock_monotonic() - cycle_start,
                    reason=self._fault_reason or self._pause_reason,
                    cycle_gap_s=cycle_gap,
                )
            cycle_epoch = self._epoch
            planner = self._planner
            last_committed = self._last_committed_q
            armed_at = self._armed_at_mono

        assert planner is not None and last_committed is not None and armed_at is not None

        # Check the configured round duration (validated against the shared upper limit).
        if self._clock_monotonic() - armed_at >= self.control_config.max_duration_s:
            self.request_pause(
                f"Single-round duration limit {self.control_config.max_duration_s:.1f}s reached"
            )
            return ServoTickReport(
                state=self.state,
                epoch=self.epoch,
                committed=False,
                target_q=None,
                candidate_q=None,
                committed_q=last_committed,
                actual_q=None,
                planned_v=None,
                planned_a=None,
                compute_s=self._clock_monotonic() - cycle_start,
                reason=self.pause_reason,
                cycle_gap_s=cycle_gap,
            )

        # Verify health, fresh arm/touch/gripper feedback, tracking gap, fresh goal, and generate candidate.
        gripper_snap: Any = None
        try:
            with self._owner_lock:
                self._check_subsystems_healthy_locked()

            arm_env = self.arm_mailbox.get_fresh(
                self.control_config.stale_s,
                max_future_skew_s=self.control_config.max_future_skew_s,
            )
            # Directly verify Touch mailbox freshness (catches stale/future Touch immediately).
            self.touch_mailbox.get_fresh(
                self.control_config.stale_s,
                max_future_skew_s=self.control_config.max_future_skew_s,
            )

            # Always check USB gripper readiness & freshness BEFORE sending servo commands (even if not recording).
            if self.control_config.gripper_enabled and self.gripper_port is not None:
                gripper_snap = self.gripper_port.latest_snapshot()
                snap_now_m = self._clock_monotonic()
                if gripper_snap is None or not gripper_snap.ready:
                    raise RuntimeError("USB gripper not ready during active control")
                if not 0.0 <= snap_now_m - gripper_snap.observed_monotonic < self.control_config.stale_s:
                    raise RuntimeError("USB gripper snapshot stale during active control")

            q_actual = arm_env.value.q
            scale = arm_env.value.speed_scaling
            if not math.isfinite(scale) or not 0.0 < scale <= 1.0:
                raise RuntimeError(f"Zero or invalid speed scaling: {scale}")

            # Preserved 0.08 rad check: measured actual vs LAST COMMITTED target.
            gaps = [abs(a - c) for a, c in zip(q_actual, last_committed)]
            worst_idx = max(range(6), key=gaps.__getitem__)
            max_tracking_gap = gaps[worst_idx]
            if self.enforce_tracking_gap and max_tracking_gap > self.control_config.tracking_gap_rad:
                raise RuntimeError(
                    f"Tracking gap exceeded {self.control_config.tracking_gap_rad:.3f} rad: "
                    f"joint={worst_idx + 1}, gap={max_tracking_gap:.6f} rad, "
                    f"actual={q_actual[worst_idx]:.6f}, last_committed={last_committed[worst_idx]:.6f}"
                )

            goal_env = self.goal_mailbox.get_fresh(
                self.control_config.stale_s,
                max_future_skew_s=self.control_config.max_future_skew_s,
            )
            goal = goal_env.value
            # Verify underlying Touch sample used to compute goal is still fresh.
            now_m = self._clock_monotonic()
            now_w = self._clock_wall()
            verify_envelope_fresh(
                "goal_touch_source",
                goal.touch_source_ts,
                goal.touch_recv_monotonic,
                self.control_config.stale_s,
                now_monotonic=now_m,
                now_wall=now_w,
                max_future_skew_s=self.control_config.max_future_skew_s,
            )

            # Plan candidate WITHOUT mutating committed state (guarded by _owner_lock).
            with self._owner_lock:
                if self._state != ControlState.ARMED or self._epoch != cycle_epoch or self._planner is not planner:
                    return ServoTickReport(
                        state=self._state,
                        epoch=self._epoch,
                        committed=False,
                        target_q=goal.target_q,
                        candidate_q=None,
                        committed_q=self._last_committed_q,
                        actual_q=q_actual,
                        planned_v=None,
                        planned_a=None,
                        compute_s=self._clock_monotonic() - cycle_start,
                        reason="discarded_before_plan_after_state_change",
                        cycle_gap_s=cycle_gap,
                    )
                candidate: PlannedStep = planner.plan_candidate(goal.target_q, speed_scaling=scale)
        except Exception as exc:
            reason = f"{type(exc).__name__}: {exc}"
            self.request_fault(reason)
            return ServoTickReport(
                state=self.state,
                epoch=self.epoch,
                committed=False,
                target_q=None,
                candidate_q=None,
                committed_q=self.last_committed_q,
                actual_q=None,
                planned_v=None,
                planned_a=None,
                compute_s=self._clock_monotonic() - cycle_start,
                reason=reason,
                cycle_gap_s=cycle_gap,
            )

        # Atomic commit under single owner lock (guarantees zero stale send after pause/fault).
        with self._owner_lock:
            self._apply_pending_stop_locked()
            if self._state != ControlState.ARMED or self._epoch != cycle_epoch:
                return ServoTickReport(
                    state=self._state,
                    epoch=self._epoch,
                    committed=False,
                    target_q=goal.target_q,
                    candidate_q=candidate.position,
                    committed_q=self._last_committed_q,
                    actual_q=q_actual,
                    planned_v=candidate.velocity,
                    planned_a=candidate.acceleration,
                    compute_s=self._clock_monotonic() - cycle_start,
                    reason="discarded_candidate_after_state_change",
                    cycle_gap_s=cycle_gap,
                )

            # Re-verify freshness & timing budget immediately before submitting to actuator.
            pre_send_m = self._clock_monotonic()
            pre_send_w = self._clock_wall()
            try:
                if self._stop_unconfirmed or self._arm_stop_unconfirmed or self._gripper_stop_unconfirmed:
                    raise RuntimeError(f"Actuator stop unconfirmed: {self._stop_unconfirmed_reason}")
                self._check_subsystems_healthy_locked()
                verify_envelope_fresh(
                    "arm_feedback",
                    arm_env.source_ts,
                    arm_env.recv_monotonic,
                    self.control_config.stale_s,
                    now_monotonic=pre_send_m,
                    now_wall=pre_send_w,
                    max_future_skew_s=self.control_config.max_future_skew_s,
                )
                verify_envelope_fresh(
                    "goal_touch_source",
                    goal.touch_source_ts,
                    goal.touch_recv_monotonic,
                    self.control_config.stale_s,
                    now_monotonic=pre_send_m,
                    now_wall=pre_send_w,
                    max_future_skew_s=self.control_config.max_future_skew_s,
                )
                if pre_send_m - cycle_start > self.control_config.period_s + self.control_config.max_lateness_s:
                    raise DeadlineMissedError("Servo calculation overran cycle timing budget before send")

                # Any attempted send requires best-effort stop_servo on pause/fault/exit.
                self._attempted_send = True
                ok = self.arm_backend.send_servo_j(
                    candidate.position,
                    max_velocity=self.control_config.max_velocity_rad_s,
                    max_acceleration=self.control_config.max_acceleration_rad_s2,
                    period_s=self.control_config.period_s,
                    lookahead_s=self.control_config.lookahead_s,
                    gain=self.control_config.gain,
                )
                if not ok:
                    raise RuntimeError("arm_backend.send_servo_j returned False")
            except Exception as exc:
                reason = f"Command submission failed ({type(exc).__name__}: {exc})"
                # Candidate was NOT committed; planner & _last_committed_q remain unchanged!
                self._transition_stop_locked(ControlState.FAULT, reason)
                return ServoTickReport(
                    state=self._state,
                    epoch=self._epoch,
                    committed=False,
                    target_q=goal.target_q,
                    candidate_q=candidate.position,
                    committed_q=self._last_committed_q,
                    actual_q=q_actual,
                    planned_v=candidate.velocity,
                    planned_a=candidate.acceleration,
                    compute_s=self._clock_monotonic() - cycle_start,
                    reason=reason,
                    cycle_gap_s=cycle_gap,
                )

            # Commit ONLY after backend confirmed acceptance.
            planner.commit(candidate)
            self._last_committed_q = candidate.position
            self._committed_ticks += 1

            # Non-blocking 125 Hz state publish for decoupled external camera/data collectors.
            if self.state_publisher is not None:
                self.state_publisher.offer_nowait(
                    {
                        "state": "ARMED",
                        "episode": self._episode_index,
                        "epoch": self._epoch,
                        "tick": self._committed_ticks,
                        "record_unix": pre_send_w,
                        "record_monotonic": pre_send_m,
                        "arm_source_unix": arm_env.source_ts,
                        "touch_source_unix": goal.touch_source_ts,
                        "target_pose": goal.target_pose.to_dict() if goal.target_pose is not None else None,
                        "target_q": list(goal.target_q),
                        "committed_q": list(candidate.position),
                        "actual_q": list(q_actual),
                        "actual_qd": list(arm_env.value.qd),
                        "tracking_gap_rad": max_tracking_gap,
                        "planned_v": list(candidate.velocity),
                        "planned_a": list(candidate.acceleration),
                        "speed_scaling": scale,
                        "orientation_locked": goal.orientation_locked,
                        "clutch_engaged": goal.clutch_engaged,
                        "gripper_actual": -1 if gripper_snap is None else gripper_snap.actual_position,
                        "gripper_requested": -1 if gripper_snap is None else gripper_snap.requested_position,
                        "gripper_object_status": -1 if gripper_snap is None else gripper_snap.object_status,
                        "gripper_motor_current_ma": -1 if gripper_snap is None else gripper_snap.motor_current_ma,
                        "gripper_observed_unix": None if gripper_snap is None else gripper_snap.observed_unix,
                    }
                )

            # Non-blocking recording enqueue (put_nowait only; queue full or worker error -> FAULT).
            if (
                ((self.control_config.recording_enabled and self.recorder is not None) or self.publication is not None)
                and pre_send_m - self._last_record_mono >= (1.0 / self.control_config.record_hz) - 1e-9
            ):
                try:
                    camera_refs: dict[str, Any] = {}
                    if self.camera_hub is not None:
                        camera_refs = self.camera_hub.snapshot_refs(self.control_config.stale_s)

                    record = {
                        "episode": self._episode_index,
                        "frame": self._episode_frame,
                        "capture_segment": self._capture_segment,
                        "epoch": self._epoch,
                        "record_unix": pre_send_w,
                        "record_monotonic": pre_send_m,
                        "arm_source_unix": arm_env.source_ts,
                        "touch_source_unix": goal.touch_source_ts,
                        "touch_input_pose": (
                            goal.touch_input_pose.to_dict() if goal.touch_input_pose is not None else None
                        ),
                        "touch_input_joints": (
                            list(goal.touch_input_joints) if goal.touch_input_joints is not None else None
                        ),
                        "target_pose": goal.target_pose.to_dict() if goal.target_pose is not None else None,
                        "target_q": list(goal.target_q),
                        "candidate_q": list(candidate.position),
                        "committed_q": list(candidate.position),
                        "actual_q": list(q_actual),
                        "actual_qd": list(arm_env.value.qd),
                        "tracking_gap_rad": max_tracking_gap,
                        "planned_v": list(candidate.velocity),
                        "planned_a": list(candidate.acceleration),
                        "speed_scaling": scale,
                        "orientation_locked": goal.orientation_locked,
                        "clutch_engaged": goal.clutch_engaged,
                        "gripper_actual": -1 if gripper_snap is None else gripper_snap.actual_position,
                        "gripper_requested": -1 if gripper_snap is None else gripper_snap.requested_position,
                        "gripper_object_status": -1 if gripper_snap is None else gripper_snap.object_status,
                        "gripper_motor_current_ma": -1 if gripper_snap is None else gripper_snap.motor_current_ma,
                        "gripper_observed_unix": None if gripper_snap is None else gripper_snap.observed_unix,
                        "camera_refs": camera_refs,
                    }
                    if self.publication is not None:
                        self.publication.offer_nowait(record)
                    if self._capture_enabled and self.control_config.recording_enabled and self.recorder is not None:
                        self.recorder.enqueue_nowait(record)
                        self._episode_frame += 1
                        self._recorded_frames += 1
                    self._last_record_mono = pre_send_m
                except (queue.Full, Exception) as exc:
                    reason = f"Recording fault ({type(exc).__name__}: {exc})"
                    self._transition_stop_locked(ControlState.FAULT, reason)
                    return ServoTickReport(
                        state=self._state,
                        epoch=self._epoch,
                        committed=True,
                        target_q=goal.target_q,
                        candidate_q=candidate.position,
                        committed_q=self._last_committed_q,
                        actual_q=q_actual,
                        planned_v=candidate.velocity,
                        planned_a=candidate.acceleration,
                        compute_s=self._clock_monotonic() - cycle_start,
                        reason=reason,
                        cycle_gap_s=cycle_gap,
                    )

            compute_s = self._clock_monotonic() - cycle_start
            return ServoTickReport(
                state=self._state,
                epoch=self._epoch,
                committed=True,
                target_q=goal.target_q,
                candidate_q=candidate.position,
                committed_q=self._last_committed_q,
                actual_q=q_actual,
                planned_v=candidate.velocity,
                planned_a=candidate.acceleration,
                compute_s=compute_s,
                reason="ok",
                cycle_gap_s=cycle_gap,
            )
