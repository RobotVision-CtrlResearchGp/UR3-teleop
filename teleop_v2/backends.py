"""Injectable fake backends, read-only ROS shadow adapter, and gated RTDE hardware adapter.

Importing this module NEVER imports rclpy, ur_rtde, minimalmodbus, pyrealsense2, or
pyorbbecsdk, and NEVER opens any network/serial/camera/robot connection.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import socket
import threading
import time
from typing import Any, Callable, Sequence

import numpy as np

from .config import CalibrationManifest, ControlConfig, MappingConfig, UR_JOINT_NAMES
from .control_core import ArmFeedback, TouchInput
from .io_workers import GripperRawStatus
from .mailbox import LatestMailbox
from .transforms import PoseSE3, finite_six, normalize_frame_id


# ---------------------------------------------------------------------------
# Offline / Test Fake Backends (zero hardware dependencies)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ArmCommandEvent:
    kind: str  # "servo_j" or "stop_servo"
    monotonic_s: float
    q: tuple[float, ...] | None


class FakeArmBackend:
    """In-memory arm simulator for offline end-to-end demo and unit tests."""

    def __init__(
        self,
        initial_q: Sequence[float],
        *,
        follow_alpha: float = 0.85,
        fail_after_sends: int | None = None,
        return_false_on_send: bool = False,
        on_send_hook: Callable[[tuple[float, ...]], None] | None = None,
        clock_monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        self._lock = threading.Lock()
        self._q = finite_six(initial_q, "initial_q")
        self._qd = (0.0,) * 6
        self._speed_scaling = 1.0
        self._follow_alpha = float(follow_alpha)
        self._fail_after_sends = fail_after_sends
        self._return_false_on_send = return_false_on_send
        self._on_send_hook = on_send_hook
        self._clock = clock_monotonic
        self._send_count = 0
        self._stop_count = 0
        self._events: list[ArmCommandEvent] = []

    @property
    def q(self) -> tuple[float, ...]:
        with self._lock:
            return self._q

    @property
    def send_count(self) -> int:
        with self._lock:
            return self._send_count

    @property
    def stop_count(self) -> int:
        with self._lock:
            return self._stop_count

    @property
    def events(self) -> tuple[ArmCommandEvent, ...]:
        with self._lock:
            return tuple(self._events)

    def set_actual_state(
        self,
        q: Sequence[float],
        qd: Sequence[float] = (0.0,) * 6,
        speed_scaling: float = 1.0,
    ) -> None:
        with self._lock:
            self._q = finite_six(q)
            self._qd = finite_six(qd)
            self._speed_scaling = float(speed_scaling)

    def read_feedback(self) -> ArmFeedback:
        with self._lock:
            return ArmFeedback(q=self._q, qd=self._qd, speed_scaling=self._speed_scaling)

    def send_servo_j(
        self,
        q: tuple[float, ...],
        *,
        max_velocity: float,
        max_acceleration: float,
        period_s: float,
        lookahead_s: float,
        gain: int,
    ) -> bool:
        target = finite_six(q)
        if self._on_send_hook is not None:
            self._on_send_hook(target)
        with self._lock:
            if self._fail_after_sends is not None and self._send_count >= self._fail_after_sends:
                raise RuntimeError("Injected servo_j transport failure")
            if self._return_false_on_send:
                return False
            self._send_count += 1
            prev_q = self._q
            alpha = self._follow_alpha
            new_q = tuple(p + alpha * (t - p) for p, t in zip(prev_q, target))
            self._qd = tuple((n - p) / max(period_s, 1e-6) for n, p in zip(new_q, prev_q))
            self._q = new_q
            self._events.append(ArmCommandEvent("servo_j", self._clock(), target))
            return True

    def stop_servo(self) -> bool:
        with self._lock:
            self._stop_count += 1
            self._qd = (0.0,) * 6
            self._events.append(ArmCommandEvent("stop_servo", self._clock(), None))
            return True


class ShadowSinkBackend:
    """No-op actuator sink for read-only ROS shadow mode (never connects to robot hardware)."""

    def __init__(self, clock_monotonic: Callable[[], float] = time.monotonic) -> None:
        self._lock = threading.Lock()
        self._clock = clock_monotonic
        self._candidate_count = 0
        self._stop_count = 0
        self._last_q: tuple[float, ...] | None = None

    @property
    def candidate_count(self) -> int:
        with self._lock:
            return self._candidate_count

    @property
    def last_q(self) -> tuple[float, ...] | None:
        with self._lock:
            return self._last_q

    def send_servo_j(
        self,
        q: tuple[float, ...],
        *,
        max_velocity: float,
        max_acceleration: float,
        period_s: float,
        lookahead_s: float,
        gain: int,
    ) -> bool:
        target = finite_six(q)
        with self._lock:
            self._candidate_count += 1
            self._last_q = target
            return True

    def stop_servo(self) -> bool:
        with self._lock:
            self._stop_count += 1
            return True


class FakeGripperBackend:
    """In-memory USB Modbus gripper fake supporting slow I/O and fault injection."""

    def __init__(
        self,
        *,
        open_position: int = 3,
        closed_position: int = 227,
        initial_position: int = 3,
        ready: bool = True,
        fault: int = 0,
        io_delay_s: float = 0.0,
        fail_on_read: bool = False,
        fail_on_move: bool = False,
        crc_recovered_every: int = 0,
    ) -> None:
        self.open_position = int(open_position)
        self.closed_position = int(closed_position)
        self._position = int(initial_position)
        self._requested = int(initial_position)
        self._ready = bool(ready)
        self._fault = int(fault)
        self._go_to = 0
        self._io_delay_s = float(io_delay_s)
        self._fail_on_read = bool(fail_on_read)
        self._fail_on_move = bool(fail_on_move)
        self._crc_recovered_every = int(crc_recovered_every)
        self._lock = threading.Lock()
        self.communication_stats: dict[str, int] = {
            "status_reads": 0,
            "crc_errors": 0,
            "recovered_reads": 0,
            "failed_reads": 0,
        }
        self.read_calls: int = 0
        self.move_calls: int = 0
        self.stop_calls: int = 0
        self.activate_calls: int = 0
        self.move_history: list[int] = []

    def _sleep_io(self) -> None:
        if self._io_delay_s > 0.0:
            time.sleep(self._io_delay_s)

    def inject_fault(self, fault_code: int = 9, ready: bool = False) -> None:
        with self._lock:
            self._fault = int(fault_code)
            self._ready = bool(ready)

    def read_status(self) -> GripperRawStatus:
        self._sleep_io()
        with self._lock:
            self.read_calls += 1
            self.communication_stats["status_reads"] += 1
            if self._fail_on_read:
                self.communication_stats["failed_reads"] += 1
                raise TimeoutError("Injected USB Modbus read timeout")
            if self._crc_recovered_every > 0 and self.read_calls % self._crc_recovered_every == 0:
                self.communication_stats["crc_errors"] += 1
                self.communication_stats["recovered_reads"] += 1
            # Move finger smoothly toward requested position.
            if self._position != self._requested and self._ready:
                step = max(-10, min(10, self._requested - self._position))
                self._position += step
                self._go_to = 1 if self._position != self._requested else 0
            return GripperRawStatus(
                activated=1 if self._ready else 0,
                activation_status=3 if self._ready else 0,
                go_to=self._go_to,
                object_status=3 if self._position == self._requested else 0,
                fault=self._fault,
                requested_position=self._requested,
                actual_position=self._position,
                motor_current_ma=120,
            )

    def move(self, position: int, speed: int | None = None, force: int | None = None) -> tuple[bool, int]:
        self._sleep_io()
        with self._lock:
            self.move_calls += 1
            if self._fail_on_move:
                raise RuntimeError("Injected USB Modbus write error")
            if not self._ready or self._fault != 0:
                raise RuntimeError("USB gripper not ready")
            clamped = max(self.open_position, min(self.closed_position, int(position)))
            self._requested = clamped
            self._go_to = 1
            self.move_history.append(clamped)
            return True, clamped

    def stop(self) -> None:
        self._sleep_io()
        with self._lock:
            self.stop_calls += 1
            self._go_to = 0
            self._requested = self._position

    def activate(self) -> None:
        # Must NEVER be called automatically by GripperWorker!
        with self._lock:
            self.activate_calls += 1
            self._ready = True
            self._fault = 0


class FakeCameraBackend:
    """In-memory synthetic RGB-D camera source for offline testing."""

    def __init__(
        self,
        name: str = "cam0",
        *,
        width: int = 32,
        height: int = 24,
        save_depth: bool = True,
        fps: float = 30.0,
        fail_after_frames: int | None = None,
        clock_wall: Callable[[], float] = time.time,
    ) -> None:
        self.name = name
        self.width = int(width)
        self.height = int(height)
        self.save_depth = bool(save_depth)
        self.fps = float(fps)
        self._fail_after_frames = fail_after_frames
        self._clock_wall = clock_wall
        self._running = False
        self._frame_idx = 0

    def start(self) -> None:
        self._running = True

    def stop(self) -> None:
        self._running = False

    def read_frame(self) -> tuple[np.ndarray, np.ndarray | None, float]:
        time.sleep(1.0 / max(self.fps, 1.0))
        if not self._running:
            raise RuntimeError("FakeCameraBackend stopped")
        if self._fail_after_frames is not None and self._frame_idx >= self._fail_after_frames:
            raise RuntimeError(f"Injected camera failure on {self.name}")
        idx = self._frame_idx
        self._frame_idx += 1
        color = np.full((self.height, self.width, 3), idx % 255, dtype=np.uint8)
        depth = (
            np.full((self.height, self.width), 500 + (idx % 200), dtype=np.uint16)
            if self.save_depth
            else None
        )
        return color, depth, self._clock_wall()

    def metadata(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "type": "fake_offline",
            "width": self.width,
            "height": self.height,
            "fps": self.fps,
            "save_depth": self.save_depth,
        }


# ---------------------------------------------------------------------------
# Real Device Adapter Wrappers (lazy imports; NEVER instantiated in offline mode)
# ---------------------------------------------------------------------------


class RobotiqModbusAdapter:
    """Lazy adapter around existing real/robotiq_modbus.py (CRC recovery preserved there)."""

    def __init__(
        self,
        port: str,
        *,
        slave_id: int = 9,
        baudrate: int = 115200,
        open_position: int = 3,
        closed_position: int = 227,
        speed: int = 30,
        force: int = 20,
    ) -> None:
        self._kwargs = dict(
            port=port,
            slave_id=slave_id,
            baudrate=baudrate,
            open_position=open_position,
            closed_position=closed_position,
            speed=speed,
            force=force,
        )
        self.open_position = int(open_position)
        self.closed_position = int(closed_position)
        self._impl: Any = None

    @property
    def communication_stats(self) -> dict[str, int]:
        if self._impl is None:
            return {}
        return dict(getattr(self._impl, "communication_stats", {}))

    def connect(self) -> None:
        from real.robotiq_modbus import RobotiqModbusGripper

        self._impl = RobotiqModbusGripper(**self._kwargs)
        self._impl.connect()
        # Give FTDI USB write slightly more headroom (0.10s, still well inside 0.20s/0.30s budgets)
        # when co-located on a shared USB host controller with RealSense D435 streaming.
        dev = getattr(self._impl, "_device", None)
        ser = getattr(dev, "serial", None)
        if ser is not None:
            ser.write_timeout = 0.10

    def disconnect(self) -> None:
        if self._impl is not None:
            self._impl.disconnect()
            self._impl = None

    def read_status(self) -> GripperRawStatus:
        if self._impl is None:
            raise RuntimeError("RobotiqModbusAdapter not connected")
        st = self._impl.read_status()
        return GripperRawStatus(
            activated=st.activated,
            activation_status=st.activation_status,
            go_to=st.go_to,
            object_status=st.object_status,
            fault=st.fault,
            requested_position=st.requested_position,
            actual_position=st.actual_position,
            motor_current_ma=st.motor_current_ma,
        )

    def move(self, position: int, speed: int | None = None, force: int | None = None) -> tuple[bool, int]:
        if self._impl is None:
            raise RuntimeError("RobotiqModbusAdapter not connected")
        return self._impl.move(position, speed=speed, force=force)

    def stop(self) -> None:
        if self._impl is not None:
            self._impl.stop()


class ExistingCameraAdapter:
    """Lazy adapter around existing real/camera_adapters.py without modifying it."""

    def __init__(self, camera_type: str, name: str, serial: str, save_depth: bool = True) -> None:
        self.camera_type = camera_type
        self.name = name
        self.serial = serial
        self.save_depth = bool(save_depth)
        self._cam: Any = None
        self._last_ts: float = -1.0

    def start(self) -> None:
        from real.camera_adapters import make_camera

        self._cam = make_camera(self.camera_type, self.name, self.serial, self.save_depth)
        self._cam.start()

    def stop(self) -> None:
        if self._cam is not None:
            self._cam.stop()
            self._cam = None

    def read_frame(self) -> tuple[np.ndarray, np.ndarray | None, float]:
        if self._cam is None:
            raise RuntimeError("ExistingCameraAdapter not started")
        last_err = getattr(self._cam, "last_error", None)
        if last_err:
            raise RuntimeError(f"Camera {self.name} adapter error: {last_err}")
        cam_thread = getattr(self._cam, "_thread", None)
        if cam_thread is not None and not cam_thread.is_alive():
            raise RuntimeError(f"Camera {self.name} underlying capture thread exited unexpectedly")
        frames = self._cam.get_latest_frames()
        if frames is None or frames["timestamp"] == self._last_ts:
            time.sleep(0.01)
            return None, None, 0.0  # type: ignore[return-value]
        self._last_ts = float(frames["timestamp"])
        return frames["color"], frames["depth"], self._last_ts

    def metadata(self) -> dict[str, Any]:
        if self._cam is not None:
            return self._cam.metadata()
        return {"name": self.name, "type": self.camera_type, "serial": self.serial, "save_depth": self.save_depth}


# ---------------------------------------------------------------------------
# Read-Only ROS Shadow Adapter (deferred rclpy import; testable message parser)
# ---------------------------------------------------------------------------


def _ros_stamp_to_float(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class ReadOnlyRosShadowAdapter:
    """Read-only ROS 2 subscriber feeding teleop_v2 mailboxes.

    - Preserves ROS header.stamp source timestamps and validates frame_id.
    - Touch /phantom/phantom/pose: driver default is mm, ROS PoseStamped divides by 1000 -> meters, frame '/map'.
    - UR TCP /ur3/actual_tcp_pose: frame 'base', meters + quaternion xyzw.
    - NEVER creates any robot control socket or motion publisher.
    - Pure message ingestion methods can be unit-tested offline without ROS.
    """

    def __init__(
        self,
        *,
        mapping_config: MappingConfig,
        arm_mailbox: LatestMailbox[ArmFeedback],
        touch_mailbox: LatestMailbox[TouchInput],
        on_button_event: Callable[[tuple[bool, ...], float], None] | None = None,
        tcp_stale_s: float = 0.30,
        max_future_skew_s: float = 0.0,
        clock_monotonic: Callable[[], float] = time.monotonic,
        clock_wall: Callable[[], float] | None = None,
        subscribe_arm: bool = True,
    ) -> None:
        mapping_config.validate()
        if not math.isfinite(max_future_skew_s) or not 0.0 <= float(max_future_skew_s) <= 0.05:
            raise ValueError(f"max_future_skew_s must be finite and in [0.0, 0.05], got {max_future_skew_s}")
        self.mapping_config = mapping_config
        self.arm_mailbox = arm_mailbox
        self.touch_mailbox = touch_mailbox
        self._on_button_event = on_button_event
        self._tcp_stale_s = float(tcp_stale_s)
        self._max_future_skew_s = float(max_future_skew_s)
        self._clock_monotonic = clock_monotonic
        self._clock_wall = arm_mailbox._clock_wall if clock_wall is None else clock_wall
        self._subscribe_arm = bool(subscribe_arm)

        self._lock = threading.Lock()
        self._latest_tcp_pose: PoseSE3 | None = None
        self._latest_tcp_source_ts: float | None = None
        self._latest_tcp_recv_mono: float | None = None
        self._latest_buttons: tuple[bool, ...] = ()
        self._rclpy: Any = None
        self._node: Any = None
        self._executor: Any = None
        self._thread: threading.Thread | None = None

    @property
    def latest_tcp_pose(self) -> PoseSE3 | None:
        with self._lock:
            return self._latest_tcp_pose

    @property
    def latest_tcp_source_ts(self) -> float | None:
        with self._lock:
            return self._latest_tcp_source_ts

    def ingest_touch_pose_msg(self, msg: Any) -> None:
        """Parse geometry_msgs/PoseStamped from /phantom/phantom/pose."""
        try:
            stamp = _ros_stamp_to_float(msg.header.stamp)
            frame_id = str(msg.header.frame_id)
            expected = normalize_frame_id(self.mapping_config.touch_pose_frame_id)
            if normalize_frame_id(frame_id) != expected:
                raise ValueError(
                    f"Touch PoseStamped frame_id {frame_id!r} != expected {self.mapping_config.touch_pose_frame_id!r}"
                )
            p = msg.pose.position
            o = msg.pose.orientation
            pose = PoseSE3.from_touch_pose(
                position=(p.x, p.y, p.z),
                quaternion_xyzw=(o.x, o.y, o.z, o.w),
                units=self.mapping_config.touch_pose_units,
                frame_id=frame_id,
            )
            with self._lock:
                buttons = self._latest_buttons
            self.touch_mailbox.put(
                TouchInput(pose=pose, buttons=buttons),
                source_ts=stamp,
                recv_monotonic=self._clock_monotonic(),
            )
        except Exception as exc:
            self.touch_mailbox.latch_error(f"Touch pose parse error: {exc}")

    def ingest_touch_joint_msg(self, msg: Any) -> None:
        """Parse sensor_msgs/JointState from /phantom/phantom/joint_states (for relative_joint mode)."""
        try:
            stamp = _ros_stamp_to_float(msg.header.stamp)
            joints = finite_six(msg.position, "touch_joints")
            names = tuple(str(n) for n in msg.name)
            with self._lock:
                buttons = self._latest_buttons
            self.touch_mailbox.put(
                TouchInput(joints=joints, joint_names=names, buttons=buttons),
                source_ts=stamp,
                recv_monotonic=self._clock_monotonic(),
            )
        except Exception as exc:
            self.touch_mailbox.latch_error(f"Touch joint parse error: {exc}")

    def ingest_arm_tcp_msg(self, msg: Any) -> None:
        """Parse geometry_msgs/PoseStamped from /ur3/actual_tcp_pose (frame 'base')."""
        try:
            stamp = _ros_stamp_to_float(msg.header.stamp)
            if not math.isfinite(stamp) or stamp < 0.0:
                raise ValueError(f"UR TCP header.stamp invalid: {stamp}")
            now_w = self._clock_wall()
            if math.isfinite(now_w) and (stamp - now_w) > self._max_future_skew_s:
                raise ValueError(
                    f"UR TCP future header.stamp={stamp:.9f} exceeds wall clock {now_w:.9f} "
                    f"by {(stamp - now_w):.4f}s (max_future_skew_s={self._max_future_skew_s:.3f}s)"
                )
            frame_id = str(msg.header.frame_id)
            expected = normalize_frame_id(self.mapping_config.ur_tcp_frame_id)
            if normalize_frame_id(frame_id) != expected:
                raise ValueError(
                    f"UR TCP frame_id {frame_id!r} != expected {self.mapping_config.ur_tcp_frame_id!r}"
                )
            p = msg.pose.position
            o = msg.pose.orientation
            pose = PoseSE3(
                position_m=(float(p.x), float(p.y), float(p.z)),
                quaternion_xyzw=(float(o.x), float(o.y), float(o.z), float(o.w)),
                frame_id=frame_id,
            )
            with self._lock:
                if self._latest_tcp_source_ts is not None and stamp < self._latest_tcp_source_ts:
                    raise ValueError(
                        f"UR TCP timestamp regressed: {stamp:.9f} < {self._latest_tcp_source_ts:.9f}"
                    )
                if self._latest_tcp_source_ts is not None and stamp == self._latest_tcp_source_ts:
                    # Duplicate TCP stamp: ignore without refreshing recv_monotonic.
                    return
                self._latest_tcp_pose = pose
                self._latest_tcp_source_ts = stamp
                self._latest_tcp_recv_mono = self._clock_monotonic()
        except Exception as exc:
            self.arm_mailbox.latch_error(f"UR TCP parse error: {exc}")

    def ingest_arm_joint_msg(self, msg: Any) -> None:
        """Parse sensor_msgs/JointState from /ur3/actual_joint_states.

        Note: ROS /ur3/actual_joint_states does not carry CB3 RTDE speed scaling, so shadow
        mode populates `speed_scaling=1.0` as an explicit placeholder (not real controller scaling).
        """
        try:
            stamp = _ros_stamp_to_float(msg.header.stamp)
            names = list(msg.name)
            if len(names) != 6 or set(names) != set(UR_JOINT_NAMES) or len(msg.position) != 6 or len(msg.velocity) != 6:
                raise ValueError("Actual arm JointState requires 6 unique UR joint names, positions, velocities")
            order = [names.index(n) for n in UR_JOINT_NAMES]
            q = tuple(float(msg.position[i]) for i in order)
            qd = tuple(float(msg.velocity[i]) for i in order)
            now_m = self._clock_monotonic()
            now_w = self._clock_wall()
            with self._lock:
                tcp_fresh = (
                    self._latest_tcp_pose is not None
                    and self._latest_tcp_recv_mono is not None
                    and self._latest_tcp_source_ts is not None
                    and 0.0 <= now_m - self._latest_tcp_recv_mono < self._tcp_stale_s
                    and -self._max_future_skew_s <= now_w - self._latest_tcp_source_ts < self._tcp_stale_s
                )
                tcp_pose = self._latest_tcp_pose if tcp_fresh else None
            self.arm_mailbox.put(
                ArmFeedback(q=q, qd=qd, speed_scaling=1.0, tcp_pose=tcp_pose),
                source_ts=stamp,
                recv_monotonic=now_m,
            )
        except Exception as exc:
            self.arm_mailbox.latch_error(f"UR joint feedback parse error: {exc}")

    def ingest_button_msg(self, msg: Any) -> None:
        buttons = tuple(bool(b) for b in getattr(msg, "buttons", ()))
        with self._lock:
            self._latest_buttons = buttons
        if self._on_button_event is not None:
            self._on_button_event(buttons, self._clock_monotonic())

    def start(self) -> None:
        """Start read-only ROS 2 subscriptions (deferred rclpy import)."""
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState, Joy

        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init()
        self._node = rclpy.create_node("teleop_v2_shadow_reader")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.mapping_config.target_mode == "pose_6d":
            self._node.create_subscription(PoseStamped, "/phantom/phantom/pose", self.ingest_touch_pose_msg, qos)
        else:
            self._node.create_subscription(
                JointState, "/phantom/phantom/joint_states", self.ingest_touch_joint_msg, qos
            )
        self._node.create_subscription(Joy, "/phantom/phantom/button", self.ingest_button_msg, qos)
        if self._subscribe_arm:
            self._node.create_subscription(JointState, "/ur3/actual_joint_states", self.ingest_arm_joint_msg, qos)
            self._node.create_subscription(PoseStamped, "/ur3/actual_tcp_pose", self.ingest_arm_tcp_msg, qos)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, name="teleop_v2_ros_shadow", daemon=True)
        self._thread.start()

    def node_names(self) -> list[str]:
        if self._node is None:
            return []
        return list(self._node.get_node_names())

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except Exception as exc:
            self.arm_mailbox.latch_error(f"ROS shadow executor ended: {exc}")

    def close(self) -> None:
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=2.0)
            self._executor = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            if self._thread.is_alive():
                raise TimeoutError(
                    "ROS shadow executor thread did not exit within 2.0s; retaining thread and node handles"
                )
            self._thread = None
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        if self._rclpy is not None and self._rclpy.ok():
            self._rclpy.shutdown()


# ---------------------------------------------------------------------------
# Gated CB3 PolyScope 3.15 RTDE Hardware Adapter (NEVER connected offline)
# ---------------------------------------------------------------------------


def verify_hardware_gate(manifest: CalibrationManifest, *, is_tty: bool) -> None:
    """Refuse physical hardware mode unless TTY + full calibration manifest checks pass."""
    errors: list[str] = []
    if not is_tty:
        errors.append("hardware mode requires an interactive on-site operator TTY (piped arming forbidden)")
    errors.extend(manifest.hardware_blockers())
    if errors:
        bullet = "\n  - ".join(errors)
        raise RuntimeError(f"Physical hardware mode refused (uncalibrated / gate failed):\n  - {bullet}")


def dashboard_preflight_cb3(host: str, timeout_s: float = 2.0) -> dict[str, str]:
    """Read-only CB3 PolyScope 3.15 dashboard check (no e-Series remote-mode calls, no power/play)."""
    with socket.create_connection((host, 29999), timeout=timeout_s) as sock:
        sock.settimeout(timeout_s)
        with sock.makefile("rwb", buffering=0) as stream:
            stream.readline(4096)
            answers: dict[str, str] = {}
            for query in ("PolyscopeVersion", "robotmode", "safetymode", "running"):
                stream.write((query + "\n").encode("ascii"))
                answers[query] = stream.readline(4096).decode().strip()
    if "3.15." not in answers["PolyscopeVersion"]:
        raise RuntimeError(f"Expected CB3 PolyScope 3.15.x, got: {answers['PolyscopeVersion']}")
    if answers["robotmode"] != "Robotmode: RUNNING" or answers["safetymode"] != "Safetymode: NORMAL":
        raise RuntimeError(f"CB3 controller not ready: {answers}")
    if answers["running"].lower() != "program running: false":
        raise RuntimeError("A robot program is already running; never start a second controller")
    return answers


class RtdeArmBackend:
    """Deferred ur_rtde resident-script backend for CB3 PolyScope 3.15.

    - Imports rtde_control / rtde_receive ONLY inside connect() after operator TTY arm & calibration gate.
    - Follows teleop_smooth_trial.py resident RTDE script design; no auto-home/park on exit.
    - Never instantiated or connected in offline or shadow modes.
    """

    def __init__(
        self,
        host: str,
        config: ControlConfig,
        manifest: CalibrationManifest,
        *,
        stop_decel_rad_s2: float = 2.0,
    ) -> None:
        config.validate()
        if config.rate_hz != 125.0:
            raise ValueError("CB3 RTDE hardware mode requires fixed 125 Hz rate")
        if not math.isfinite(stop_decel_rad_s2) or not 0.5 <= float(stop_decel_rad_s2) <= 4.0:
            raise ValueError(f"stop_decel_rad_s2 must be finite in [0.5, 4.0], got {stop_decel_rad_s2}")
        self.host = str(host)
        self.config = config
        self.manifest = manifest
        self.stop_decel_rad_s2 = float(stop_decel_rad_s2)
        self._lock = threading.RLock()
        self._control: Any = None
        self._receive: Any = None
        self._attempted_send: bool = False
        self._prev_stamp: float | None = None
        self._stamp_at: float = 0.0

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self._control is not None and self._receive is not None

    @property
    def is_program_running(self) -> bool:
        with self._lock:
            return bool(self._control is not None and self._receive is not None and self._control.isProgramRunning())

    def connect(self, *, is_tty: bool) -> dict[str, str]:
        with self._lock:
            verify_hardware_gate(self.manifest, is_tty=is_tty)
            answers = dashboard_preflight_cb3(self.host)

            import rtde_control
            import rtde_receive

            try:
                self._receive = rtde_receive.RTDEReceiveInterface(self.host, self.config.rate_hz)
                flags = (
                    rtde_control.RTDEControlInterface.FLAG_UPLOAD_SCRIPT
                    | rtde_control.RTDEControlInterface.FLAG_NO_WAIT
                )
                self._control = rtde_control.RTDEControlInterface(
                    self.host, self.config.rate_hz, flags, 50002, 0
                )
                deadline = time.monotonic() + 3.0
                while not self._control.isProgramRunning():
                    if time.monotonic() > deadline:
                        raise RuntimeError("RTDE resident controller script did not start")
                    time.sleep(0.02)
                if not self._control.setWatchdog(self.config.watchdog_hz):
                    raise RuntimeError("Failed to configure CB3 controller-side watchdog")
                self._prev_stamp = None
                self._attempted_send = False
                self._stamp_at = time.monotonic()
                return answers
            except BaseException:
                self.close()
                raise

    def kick_watchdog(self) -> bool:
        """Kick the CB3 controller-side watchdog (e.g. while PAUSED between armed episodes)."""
        with self._lock:
            if self._control is None:
                raise RuntimeError("RtdeArmBackend is not connected")
            return bool(self._control.kickWatchdog())

    def read_feedback(self, *, only_if_new: bool = False) -> ArmFeedback | None:
        with self._lock:
            if self._receive is None or self._control is None:
                raise RuntimeError("RtdeArmBackend is not connected")
            stamp = float(self._receive.getTimestamp())
            now = time.monotonic()
            if not math.isfinite(stamp) or (self._prev_stamp is not None and stamp < self._prev_stamp):
                raise RuntimeError("RTDE controller timestamp invalid or regressed")
            is_new = stamp != self._prev_stamp
            if is_new:
                self._prev_stamp, self._stamp_at = stamp, now
            if now - self._stamp_at >= self.config.stale_s:
                raise RuntimeError("RTDE receive timestamp stopped advancing")
            if not self._control.isProgramRunning():
                raise RuntimeError("CB3 RTDE controller script stopped; no automatic restart")
            if only_if_new and not is_new:
                return None
            q = finite_six(self._receive.getActualQ(), "rtde_actual_q")
            qd = finite_six(self._receive.getActualQd(), "rtde_actual_qd")
            scale = float(self._receive.getSpeedScaling()) * float(self._receive.getTargetSpeedFraction())
            if not math.isfinite(scale) or not 0.0 < scale <= 1.000001:
                raise RuntimeError(f"RTDE controller speed scaling zero/invalid: {scale}")
            tcp_raw = self._receive.getActualTCPPose()
            tcp_pose = PoseSE3.from_ur_tcp_rotvec(tcp_raw, frame_id="base")
            return ArmFeedback(q=q, qd=qd, speed_scaling=min(scale, 1.0), tcp_pose=tcp_pose)

    def send_servo_j(
        self,
        q: tuple[float, ...],
        *,
        max_velocity: float,
        max_acceleration: float,
        period_s: float,
        lookahead_s: float,
        gain: int,
    ) -> bool:
        target = finite_six(q, "rtde_servo_q")
        with self._lock:
            if self._control is None:
                raise RuntimeError("RtdeArmBackend is not connected")
            self._attempted_send = True
            # servoJ writes input_int_register_0 = 11 at 125 Hz, which itself satisfies
            # rtde_set_watchdog("input_int_register_0", ...). Calling kickWatchdog() right
            # after servoJ overwrites input_int_register_0 with 0 (NO_CMD) before CB3's 8 ms
            # rtde_control loop consumes cmd=11; use kick_watchdog() only while idle/PAUSED.
            return bool(
                self._control.servoJ(list(target), max_velocity, max_acceleration, period_s, lookahead_s, gain)
            )

    def stop_servo(self) -> bool:
        with self._lock:
            if self._control is None:
                return True
            return bool(self._control.servoStop(self.stop_decel_rad_s2))

    def close(self) -> list[str]:
        """Software stop + disconnect ONLY; NEVER homes or parks the arm."""
        errors: list[str] = []
        with self._lock:
            if self._control is not None:
                if self._attempted_send:
                    try:
                        if not self._control.servoStop(self.stop_decel_rad_s2):
                            errors.append("servoStop returned False")
                    except Exception as exc:
                        errors.append(f"servoStop: {exc}")
                try:
                    self._control.stopScript()
                except Exception as exc:
                    errors.append(f"stopScript: {exc}")
                try:
                    self._control.disconnect()
                except Exception as exc:
                    errors.append(f"control disconnect: {exc}")
                self._control = None
            if self._receive is not None:
                try:
                    self._receive.disconnect()
                except Exception as exc:
                    errors.append(f"receive disconnect: {exc}")
                self._receive = None
            self._prev_stamp = None
            self._attempted_send = False
        return errors
