"""Decoupled background I/O workers: USB gripper owner, camera samplers, async recorder."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import queue
import socket
import threading
import time
from typing import Any, Callable, Protocol

import numpy as np


@dataclass(frozen=True)
class GripperRawStatus:
    activated: int
    activation_status: int
    go_to: int
    object_status: int
    fault: int
    requested_position: int
    actual_position: int
    motor_current_ma: int

    @property
    def ready(self) -> bool:
        return self.activated == 1 and self.activation_status == 3 and self.fault == 0


@dataclass(frozen=True)
class GripperSnapshot:
    ready: bool
    fault: int
    actual_position: int
    requested_position: int
    go_to: int
    observed_unix: float
    observed_monotonic: float
    communication_stats: dict[str, int]
    error: str | None = None
    object_status: int = 0
    motor_current_ma: int = 0


@dataclass(frozen=True)
class GripperCommand:
    position: int
    speed: int | None = None
    force: int | None = None
    submitted_monotonic: float = 0.0


@dataclass(frozen=True)
class GripperStopStatus:
    """Observable async stop-execution status for a requested stop generation."""

    requested_seq: int
    confirmed_seq: int
    failed_seq: int
    pending: bool
    confirmed: bool
    failed: bool
    error: str | None = None


class GripperBackend(Protocol):
    """Hardware or fake USB Modbus gripper interface (CRC read recovery stays in driver)."""

    communication_stats: dict[str, int]
    open_position: int
    closed_position: int

    def read_status(self) -> GripperRawStatus: ...
    def move(self, position: int, speed: int | None = None, force: int | None = None) -> tuple[bool, int]: ...
    def stop(self) -> None: ...


class GripperButtonPolicy:
    """Preserves original Touch grey/white buttons strictly for gripper open/close.

    Never hijacks grey/white buttons as clutch or orientation lock.
    """

    def __init__(
        self,
        *,
        open_position: int = 3,
        closed_position: int = 227,
        step_size: int = 8,
        mode: str = "continuous",
        step_interval_s: float = 0.12,
    ) -> None:
        if not 0 <= open_position < closed_position <= 255:
            raise ValueError("open_position must satisfy 0 <= open < closed <= 255")
        if mode not in ("continuous", "binary", "hold_force"):
            raise ValueError("Gripper button mode must be 'hold_force', 'continuous', or 'binary'")
        if int(step_size) <= 0:
            raise ValueError("step_size must be positive")
        if not math.isfinite(step_interval_s) or float(step_interval_s) <= 0.0:
            raise ValueError("step_interval_s must be finite and positive")
        self.open_position = int(open_position)
        self.closed_position = int(closed_position)
        self.step_size = int(step_size)
        self.mode = mode
        self.step_interval_s = float(step_interval_s)
        self._last_step_mono: float = -math.inf
        self._prev_grey: bool = False
        self._prev_white: bool = False
        self._hold_closing: bool = False

    def sync_idle(self, grey_held: bool, white_held: bool) -> None:
        """Track button state while PAUSED/unready so edges stay accurate on re-arm."""
        self._prev_grey = bool(grey_held)
        self._prev_white = bool(white_held)
        self._hold_closing = False

    def clear_hold(self) -> None:
        """Clear any in-flight hold-close latch across PAUSE/ARM transitions."""
        self._hold_closing = False

    def compute_target(
        self,
        grey_held: bool,
        white_held: bool,
        current_position: int,
        now_monotonic: float,
        *,
        object_status: int | None = None,
        requested_position: int | None = None,
    ) -> int | None:
        """Return raw gripper target [open_position, closed_position], or None if no command."""
        grey = bool(grey_held)
        white = bool(white_held)
        grey_pressed = grey and not self._prev_grey
        grey_released = (not grey) and self._prev_grey
        white_pressed = white and not self._prev_white
        self._prev_grey, self._prev_white = grey, white

        if grey and white:
            # Both buttons pressed simultaneously does not step gripper (legacy recording toggle).
            self._hold_closing = False
            return None

        cur = int(current_position)
        if self.mode == "hold_force":
            # Grey hold-to-close with Robotiq hardware force-feedback auto-stop (gOBJ == 2);
            # White single tap immediately fully opens.
            if white_pressed and not grey:
                self._hold_closing = False
                if cur == self.open_position and requested_position in (None, self.open_position):
                    return None
                return self.open_position
            if grey_pressed and not white:
                if cur == self.closed_position and requested_position in (None, self.closed_position):
                    self._hold_closing = False
                    return None
                self._hold_closing = True
                return self.closed_position
            if grey_released and not white:
                was_closing = self._hold_closing
                self._hold_closing = False
                if not was_closing:
                    return None
                # gOBJ == 2 (STOPPED_INNER_OBJECT): firmware already stopped on object at rFR — keep holding!
                if object_status == 2:
                    return None
                # Already finished closing to endpoint with no object.
                if object_status == 3 and requested_position == self.closed_position:
                    return None
                # Still moving in free air (or short tap before poll updated): halt cleanly at current position.
                return max(self.open_position, min(self.closed_position, cur))
            return None

        if not grey and not white:
            return None

        if self.mode == "binary":
            if grey_pressed:
                return None if cur == self.closed_position else self.closed_position
            if white_pressed:
                return None if cur == self.open_position else self.open_position
            return None

        # Continuous stepping while button held; deduplicate when already at endpoint.
        if (grey_pressed or white_pressed) or (now_monotonic - self._last_step_mono >= self.step_interval_s):
            self._last_step_mono = now_monotonic
            delta = self.step_size if grey else -self.step_size
            new_pos = max(self.open_position, min(self.closed_position, cur + delta))
            return None if new_pos == cur else new_pos
        return None


class GripperWorker:
    """Sole background owner of the USB gripper backend.

    - Latest-command slot only: newer commands overwrite pending commands (no backlog).
    - Serializes status polling, move writes, and stop writes on one worker thread.
    - NEVER calls activate() automatically and NEVER retries failed move writes.
    - Reports measured timestamped status and propagates errors immediately to control core.
    """

    def __init__(
        self,
        backend: GripperBackend,
        *,
        poll_hz: float = 10.0,
        on_fault: Callable[[str], None] | None = None,
        clock_monotonic: Callable[[], float] = time.monotonic,
        clock_wall: Callable[[], float] = time.time,
    ) -> None:
        if not math.isfinite(poll_hz) or poll_hz <= 0.0:
            raise ValueError("poll_hz must be finite and positive")
        self.backend = backend
        self.poll_period_s = 1.0 / poll_hz
        self._on_fault = on_fault
        self._clock_monotonic = clock_monotonic
        self._clock_wall = clock_wall

        self._slot_lock = threading.Lock()
        self._stop_cond = threading.Condition(self._slot_lock)
        self._lifecycle_lock = threading.Lock()
        self._pending_cmd: GripperCommand | None = None
        self._stop_requested: bool = False
        self._stop_seq: int = 0
        self._stop_confirmed_seq: int = 0
        self._stop_failed_seq: int = 0
        self._stop_failure_reason: str | None = None
        self._wake = threading.Event()

        self._state_lock = threading.Lock()
        self._latest_snapshot: GripperSnapshot | None = None
        self._worker_error: str | None = None
        self._io_error: str | None = None
        self._commands_submitted: int = 0
        self._commands_overwritten: int = 0
        self._commands_sent: int = 0

        self._stop_thread = threading.Event()
        self._thread: threading.Thread | None = None
        self._run_gen: int = 0
        self._started: bool = False
        self._stopping: bool = False
        self._shutdown_error: str | None = None

    def start(self) -> None:
        with self._lifecycle_lock:
            if self._stopping or (
                self._thread is not None and self._thread.is_alive() and self._stop_thread.is_set()
            ):
                raise RuntimeError(
                    "Cannot restart GripperWorker while previous USB owner thread is still alive or exiting; "
                    "confirm termination via stop() first"
                )
            if self._shutdown_error is not None:
                raise RuntimeError(
                    f"Cannot start GripperWorker while shutdown timeout error is latched ({self._shutdown_error}); "
                    "finalize stop() and call clear_error() first"
                )
            if self._thread is not None and self._thread.is_alive():
                return
            self._run_gen += 1
            stop_ev = threading.Event()
            wake_ev = threading.Event()
            self._stop_thread = stop_ev
            self._wake = wake_ev
            self._started = True
            self._stopping = False
            self._thread = threading.Thread(
                target=self._run_loop,
                args=(stop_ev, wake_ev),
                name="teleop_v2_usb_gripper",
                daemon=True,
            )
            self._thread.start()

    def stop(self, timeout_s: float = 2.5) -> None:
        with self._lifecycle_lock:
            gen = self._run_gen
            thread = self._thread
            stop_ev = self._stop_thread
            wake_ev = self._wake
            if thread is None:
                return
            self._stopping = True
            stop_ev.set()
            wake_ev.set()

        thread.join(timeout=timeout_s)

        err_to_report: str | None = None
        with self._lifecycle_lock:
            # Generation + thread identity guard: a stale stop whose generation was already
            # finalized (or superseded by a newer start()) MUST NOT mutate current state.
            if self._run_gen != gen or self._thread is not thread:
                return
            if thread.is_alive():
                # Retain live thread handle to prevent starting a second USB owner.
                self._thread = thread
                self._stopping = True
                err_to_report = (
                    f"USB gripper worker thread did not exit within {timeout_s:.2f}s "
                    "(underlying backend read/write may be blocked and uncancellable); "
                    "retaining thread handle to preserve single USB owner"
                )
                self._shutdown_error = err_to_report
            else:
                self._thread = None
                self._started = False
                self._stopping = False

        if err_to_report is not None:
            with self._slot_lock:
                if self._stop_seq > self._stop_confirmed_seq:
                    self._stop_failed_seq = max(self._stop_failed_seq, self._stop_seq)
                    self._stop_failure_reason = err_to_report
                self._stop_cond.notify_all()
            self._latch_worker_fault(err_to_report, is_io_error=True)
            raise TimeoutError(err_to_report)

    def submit_target(self, position: int, speed: int | None = None, force: int | None = None) -> None:
        """Non-blocking latest-command slot write (never blocks servo, never builds backlog)."""
        clamped = max(self.backend.open_position, min(self.backend.closed_position, int(position)))
        cmd = GripperCommand(
            position=clamped,
            speed=speed,
            force=force,
            submitted_monotonic=self._clock_monotonic(),
        )
        with self._slot_lock:
            if self._pending_cmd is not None:
                self._commands_overwritten += 1
            self._pending_cmd = cmd
            self._commands_submitted += 1
        self._wake.set()

    def request_stop(self, *, allow_recovery_attempt: bool = False) -> int:
        """Non-blocking stop request returning monotonic stop_seq.

        Clears any pending move command and wakes the sole USB owner thread without
        performing USB I/O on the caller's thread. Raises immediately if the USB owner
        thread is dead/hung/timed-out or (unless allow_recovery_attempt=True on a live
        worker) already has a latched USB I/O failure, without queuing a conflicting
        background stop behind a failed request.
        """
        with self._lifecycle_lock:
            shutdown_err = self._shutdown_error
            stopping = self._stopping
            started = self._started
            stop_set = self._stop_thread.is_set()
            thread_alive = self._thread is not None and self._thread.is_alive()
            wake = self._wake

        immediate_err: str | None = None
        if shutdown_err is not None:
            immediate_err = f"USB gripper stop unconfirmed (shutdown error): {shutdown_err}"
        elif stopping and thread_alive:
            immediate_err = "USB gripper stop unconfirmed (worker thread is still exiting/blocked)"
        elif started and not stop_set and not thread_alive:
            immediate_err = "USB gripper stop unconfirmed (worker thread died unexpectedly)"
        elif not allow_recovery_attempt:
            with self._state_lock:
                io_err = self._io_error
            if io_err is not None:
                immediate_err = f"USB gripper stop unconfirmed (USB I/O failure): {io_err}"

        if immediate_err is not None:
            with self._slot_lock:
                self._pending_cmd = None
                self._stop_seq += 1
                seq = self._stop_seq
                self._stop_failed_seq = max(self._stop_failed_seq, seq)
                self._stop_failure_reason = immediate_err
                self._stop_cond.notify_all()
            raise RuntimeError(immediate_err)

        with self._slot_lock:
            self._pending_cmd = None
            self._stop_requested = True
            self._stop_seq += 1
            seq = self._stop_seq
        wake.set()
        return seq

    def stop_status(self, required_seq: int | None = None) -> GripperStopStatus:
        """Inspect whether requested stop generation has actually been confirmed or failed."""
        with self._lifecycle_lock:
            shutdown_err = self._shutdown_error
            stopping = self._stopping
            started = self._started
            stop_set = self._stop_thread.is_set()
            thread_alive = self._thread is not None and self._thread.is_alive()
        with self._state_lock:
            io_err = self._io_error
        with self._slot_lock:
            req = self._stop_seq if required_seq is None else max(int(required_seq), self._stop_seq)
            confirmed_seq = self._stop_confirmed_seq
            failed_seq = self._stop_failed_seq
            fail_reason = self._stop_failure_reason

        if req <= 0:
            return GripperStopStatus(
                requested_seq=0,
                confirmed_seq=confirmed_seq,
                failed_seq=failed_seq,
                pending=False,
                confirmed=True,
                failed=False,
                error=None,
            )
        confirmed = confirmed_seq >= req
        if confirmed:
            return GripperStopStatus(
                requested_seq=req,
                confirmed_seq=confirmed_seq,
                failed_seq=failed_seq,
                pending=False,
                confirmed=True,
                failed=False,
                error=None,
            )
        dead_worker = started and not stop_set and not thread_alive
        hung_worker = (shutdown_err is not None) or (stopping and thread_alive)
        failed = (failed_seq >= req) or dead_worker or hung_worker
        err: str | None = None
        if failed:
            if failed_seq >= req and fail_reason:
                err = fail_reason
            elif shutdown_err is not None:
                err = shutdown_err
            elif stopping and thread_alive:
                err = "USB gripper worker thread is still exiting/blocked before confirming stop"
            elif dead_worker:
                err = "USB gripper worker thread died before confirming stop"
            elif io_err is not None:
                err = io_err
            else:
                err = f"USB gripper stop seq={req} failed"
        return GripperStopStatus(
            requested_seq=req,
            confirmed_seq=confirmed_seq,
            failed_seq=failed_seq,
            pending=not failed,
            confirmed=False,
            failed=failed,
            error=err,
        )

    def wait_stop_confirmed(self, required_seq: int | None = None, timeout_s: float = 0.5) -> GripperStopStatus:
        """Bounded wait for async stop execution (used only in explicit recovery, never on servo loop)."""
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while True:
            st = self.stop_status(required_seq)
            if st.confirmed or st.failed:
                return st
            with self._lifecycle_lock:
                has_live_thread = self._thread is not None and self._thread.is_alive()
            if not has_live_thread:
                return st
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return self.stop_status(required_seq)
            with self._slot_lock:
                if self._stop_confirmed_seq >= st.requested_seq or self._stop_failed_seq >= st.requested_seq:
                    continue
                self._stop_cond.wait(timeout=min(remaining, 0.05))

    def latest_snapshot(self) -> GripperSnapshot | None:
        with self._state_lock:
            return self._latest_snapshot

    def check_health(self) -> str | None:
        with self._lifecycle_lock:
            if self._shutdown_error is not None:
                return self._shutdown_error
            if self._stopping and self._thread is not None and self._thread.is_alive():
                return "USB gripper worker thread is still exiting"
            started = self._started
            stopping = self._stopping
            stop_set = self._stop_thread.is_set()
            thread_alive = self._thread is not None and self._thread.is_alive()
        with self._state_lock:
            if self._worker_error is not None:
                return self._worker_error
            if started and not stopping and not stop_set and not thread_alive:
                self._worker_error = "USB gripper worker thread died unexpectedly"
                return self._worker_error
            return None

    def clear_error(self) -> None:
        with self._lifecycle_lock:
            if self._stopping or (
                self._thread is not None and self._thread.is_alive() and self._stop_thread.is_set()
            ):
                raise RuntimeError(
                    "Cannot clear GripperWorker error while previous worker thread is still alive "
                    "or stop has not been finalized via stop()"
                )
            self._shutdown_error = None
        with self._state_lock:
            self._worker_error = None
            self._io_error = None

    def stats(self) -> dict[str, int]:
        with self._slot_lock:
            return {
                "commands_submitted": self._commands_submitted,
                "commands_overwritten": self._commands_overwritten,
                "commands_sent": self._commands_sent,
            }

    def _latch_worker_fault(
        self,
        reason: str,
        raw: GripperRawStatus | None = None,
        *,
        is_io_error: bool = False,
    ) -> None:
        now_m = self._clock_monotonic()
        now_w = self._clock_wall()
        snap = GripperSnapshot(
            ready=False,
            fault=-1 if raw is None else raw.fault,
            actual_position=-1 if raw is None else raw.actual_position,
            requested_position=-1 if raw is None else raw.requested_position,
            go_to=0 if raw is None else raw.go_to,
            observed_unix=now_w,
            observed_monotonic=now_m,
            communication_stats=dict(getattr(self.backend, "communication_stats", {})),
            error=reason,
            object_status=0 if raw is None else raw.object_status,
            motor_current_ma=0 if raw is None else raw.motor_current_ma,
        )
        with self._state_lock:
            self._latest_snapshot = snap
            if self._worker_error is None:
                self._worker_error = reason
            if is_io_error and self._io_error is None:
                self._io_error = reason
        if self._on_fault is not None:
            self._on_fault(reason)

    def step_once(self) -> GripperSnapshot | None:
        """Execute one serialized USB owner step (stop > move > status poll)."""
        with self._slot_lock:
            do_stop = self._stop_requested
            stop_target_seq = self._stop_seq if do_stop else 0
            self._stop_requested = False
            cmd = None if do_stop else self._pending_cmd
            self._pending_cmd = None

        with self._state_lock:
            move_blocked = (self._worker_error is not None) or (
                self._latest_snapshot is not None and not self._latest_snapshot.ready
            )

        try:
            if do_stop:
                try:
                    self.backend.stop()
                except BaseException as exc:
                    reason = f"USB gripper stop write failed (seq={stop_target_seq}): {type(exc).__name__}: {exc}"
                    with self._slot_lock:
                        self._stop_failed_seq = max(self._stop_failed_seq, stop_target_seq)
                        self._stop_failure_reason = reason
                        self._stop_cond.notify_all()
                    self._latch_worker_fault(reason, is_io_error=True)
                    return self.latest_snapshot()
                with self._slot_lock:
                    if stop_target_seq > self._stop_confirmed_seq:
                        self._stop_confirmed_seq = stop_target_seq
                    if self._stop_confirmed_seq >= self._stop_failed_seq:
                        self._stop_failure_reason = None
                    self._stop_cond.notify_all()
            elif cmd is not None and not move_blocked:
                # Single write attempt; NO automatic retry of motion writes, NO auto-activation,
                # and NEVER issue motion writes while faulted or unready (fail-closed).
                self.backend.move(cmd.position, speed=cmd.speed, force=cmd.force)
                with self._slot_lock:
                    self._commands_sent += 1

            raw = self.backend.read_status()
            now_m = self._clock_monotonic()
            now_w = self._clock_wall()
            if raw.fault != 0:
                self._latch_worker_fault(
                    f"USB gripper hardware fault 0x{raw.fault:02X} (activated={raw.activated}, "
                    f"activation_status={raw.activation_status}); no automatic activation sent",
                    raw=raw,
                )
                return self.latest_snapshot()
            if not raw.ready:
                # Unactivated state (fault=0) is valid while PAUSED: publish ready=False without
                # spamming FAULT; arm() refuses unready gripper and ARMED ticks fault immediately.
                snap = GripperSnapshot(
                    ready=False,
                    fault=raw.fault,
                    actual_position=raw.actual_position,
                    requested_position=raw.requested_position,
                    go_to=raw.go_to,
                    observed_unix=now_w,
                    observed_monotonic=now_m,
                    communication_stats=dict(getattr(self.backend, "communication_stats", {})),
                    error=(
                        f"USB gripper not activated/ready (activated={raw.activated}, "
                        f"activation_status={raw.activation_status}); no automatic activation sent"
                    ),
                    object_status=raw.object_status,
                    motor_current_ma=raw.motor_current_ma,
                )
                with self._state_lock:
                    self._latest_snapshot = snap
                return snap

            snap = GripperSnapshot(
                ready=True,
                fault=raw.fault,
                actual_position=raw.actual_position,
                requested_position=raw.requested_position,
                go_to=raw.go_to,
                observed_unix=now_w,
                observed_monotonic=now_m,
                communication_stats=dict(getattr(self.backend, "communication_stats", {})),
                error=None,
                object_status=raw.object_status,
                motor_current_ma=raw.motor_current_ma,
            )
            with self._state_lock:
                self._latest_snapshot = snap
            return snap
        except BaseException as exc:
            self._latch_worker_fault(
                f"USB gripper I/O error: {type(exc).__name__}: {exc}",
                is_io_error=True,
            )
            return self.latest_snapshot()

    def _run_loop(self, stop_event: threading.Event, wake_event: threading.Event) -> None:
        try:
            while not stop_event.is_set():
                started = self._clock_monotonic()
                self.step_once()
                if stop_event.is_set():
                    break
                remaining = self.poll_period_s - (self._clock_monotonic() - started)
                if remaining > 0.0:
                    wake_event.wait(remaining)
                    wake_event.clear()
        finally:
            # Flush any pending stop request on the sole USB owner thread before exit.
            with self._slot_lock:
                pending_stop = self._stop_requested
                stop_target_seq = self._stop_seq if pending_stop else 0
                self._stop_requested = False
            if pending_stop:
                try:
                    self.backend.stop()
                except Exception as exc:
                    reason = (
                        f"USB gripper stop flush error (seq={stop_target_seq}): "
                        f"{type(exc).__name__}: {exc}"
                    )
                    with self._slot_lock:
                        self._stop_failed_seq = max(self._stop_failed_seq, stop_target_seq)
                        self._stop_failure_reason = reason
                        self._stop_cond.notify_all()
                    self._latch_worker_fault(reason, is_io_error=True)
                else:
                    with self._slot_lock:
                        if stop_target_seq > self._stop_confirmed_seq:
                            self._stop_confirmed_seq = stop_target_seq
                        if self._stop_confirmed_seq >= self._stop_failed_seq:
                            self._stop_failure_reason = None
                        self._stop_cond.notify_all()


@dataclass(frozen=True)
class CameraFrameRef:
    """Lightweight immutable frame reference passed off-thread without copying on servo loop."""

    name: str
    color: np.ndarray
    depth: np.ndarray | None
    source_unix: float
    recv_monotonic: float
    seq: int


class CameraSource(Protocol):
    name: str
    save_depth: bool

    def start(self) -> None: ...
    def stop(self) -> None: ...
    def read_frame(self) -> tuple[np.ndarray, np.ndarray | None, float]: ...
    def metadata(self) -> dict[str, Any]: ...


class CameraSampler:
    """Dedicated background sampler for a single camera source."""

    def __init__(
        self,
        source: CameraSource,
        *,
        on_fault: Callable[[str], None] | None = None,
        clock_monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        self.source = source
        self._on_fault = on_fault
        self._clock_monotonic = clock_monotonic
        self._lock = threading.Lock()
        self._lifecycle_lock = threading.Lock()
        self._latest: CameraFrameRef | None = None
        self._error: str | None = None
        self._seq: int = 0
        self._last_source_unix: float | None = None
        self._started: bool = False
        self._stopping: bool = False
        self._shutdown_error: str | None = None
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._run_gen: int = 0
        self._source_started: bool = False
        self._source_starting_gen: int | None = None
        self._source_stopping_gen: int | None = None
        self._source_stop_done = threading.Event()
        self._source_stop_done.set()

    @property
    def name(self) -> str:
        return self.source.name

    def start(self) -> None:
        with self._lifecycle_lock:
            if (
                self._stopping
                or self._source_stopping_gen is not None
                or self._source_starting_gen is not None
                or (self._thread is not None and self._thread.is_alive() and self._stop_event.is_set())
            ):
                raise RuntimeError(
                    f"Cannot restart CameraSampler({self.name}) while previous reader thread, source.start(), "
                    "or source.stop() is still active; confirm termination via stop() first"
                )
            if self._shutdown_error is not None:
                raise RuntimeError(
                    f"Cannot start CameraSampler({self.name}) while shutdown timeout error is latched "
                    f"({self._shutdown_error}); finalize stop() and call clear_error() first"
                )
            if self._thread is not None and self._thread.is_alive():
                return
            self._run_gen += 1
            gen = self._run_gen
            self._source_starting_gen = gen

        # Run potentially slow device start() OUTSIDE _lifecycle_lock so check_health() never blocks.
        try:
            self.source.start()
        except BaseException:
            with self._lifecycle_lock:
                if self._source_starting_gen == gen:
                    self._source_starting_gen = None
            raise

        with self._lifecycle_lock:
            if self._run_gen != gen or self._source_starting_gen != gen:
                return
            self._source_starting_gen = None
            self._source_started = True
            self._last_source_unix = None
            stop_ev = threading.Event()
            self._stop_event = stop_ev
            self._started = True
            self._stopping = False
            self._thread = threading.Thread(
                target=self._run_loop,
                args=(stop_ev,),
                name=f"teleop_v2_cam_{self.name}",
                daemon=True,
            )
            self._thread.start()

    def stop(self, timeout_s: float = 2.0) -> None:
        wait_source_done: threading.Event | None = None
        claim_source_stop = False
        thread_to_join: threading.Thread | None = None

        with self._lifecycle_lock:
            if self._source_starting_gen is not None:
                raise RuntimeError(
                    f"Cannot stop CameraSampler({self.name}) while source.start() is still in progress"
                )
            gen = self._run_gen
            thread = self._thread
            stop_ev = self._stop_event
            if self._source_stopping_gen == gen:
                # Another concurrent stop() for this exact generation is already running source.stop().
                wait_source_done = self._source_stop_done
            elif thread is not None:
                self._stopping = True
                stop_ev.set()
                thread_to_join = thread
            elif self._source_started:
                self._stopping = True
                self._source_stopping_gen = gen
                self._source_stop_done = threading.Event()
                claim_source_stop = True
            else:
                # Already completely stopped; nothing to do (idempotent).
                return

        if wait_source_done is not None:
            if not wait_source_done.wait(timeout=timeout_s):
                raise TimeoutError(
                    f"Camera {self.name} source.stop() did not finish within {timeout_s:.2f}s"
                )
            return

        if thread_to_join is not None:
            thread_to_join.join(timeout=timeout_s)
            err_to_report: str | None = None
            with self._lifecycle_lock:
                # Generation + thread identity guard: stale stop MUST NOT touch newer generation!
                if self._run_gen != gen or self._thread is not thread_to_join:
                    return
                if thread_to_join.is_alive():
                    # Retain live thread handle; do not race source.stop() against a blocked read_frame().
                    self._thread = thread_to_join
                    self._stopping = True
                    err_to_report = (
                        f"Camera {self.name} worker thread did not exit within {timeout_s:.2f}s "
                        "(underlying read_frame may be blocked and uncancellable); "
                        "retaining thread handle and deferring source.stop()"
                    )
                    self._shutdown_error = err_to_report
                    with self._lock:
                        if self._error is None:
                            self._error = err_to_report
                else:
                    self._thread = None
                    self._started = False
                    if self._source_started and self._source_stopping_gen is None:
                        # Keep self._stopping=True until source.stop() finishes so start() cannot race it!
                        self._source_stopping_gen = gen
                        self._source_stop_done = threading.Event()
                        claim_source_stop = True
                    elif self._source_stopping_gen == gen:
                        wait_source_done = self._source_stop_done
                    else:
                        self._stopping = False
            if err_to_report is not None:
                if self._on_fault is not None:
                    try:
                        self._on_fault(err_to_report)
                    except Exception:
                        pass
                raise TimeoutError(err_to_report)
            if wait_source_done is not None:
                if not wait_source_done.wait(timeout=timeout_s):
                    raise TimeoutError(
                        f"Camera {self.name} source.stop() did not finish within {timeout_s:.2f}s"
                    )
                return

        if claim_source_stop:
            source_exc: Exception | None = None
            try:
                self.source.stop()
            except Exception as exc:
                source_exc = exc
            finally:
                with self._lifecycle_lock:
                    if self._run_gen == gen and self._source_stopping_gen == gen:
                        self._source_started = False
                        self._source_stopping_gen = None
                        self._stopping = False
                        self._source_stop_done.set()
            if source_exc is not None:
                reason = f"Camera {self.name} source.stop() failed: {type(source_exc).__name__}: {source_exc}"
                with self._lock:
                    if self._error is None:
                        self._error = reason
                raise RuntimeError(reason) from source_exc

    def latest_ref(self) -> CameraFrameRef | None:
        with self._lock:
            return self._latest

    def check_health(self) -> str | None:
        with self._lifecycle_lock:
            if self._shutdown_error is not None:
                return self._shutdown_error
            if self._stopping and (
                self._source_stopping_gen is not None
                or (self._thread is not None and self._thread.is_alive())
            ):
                return f"Camera {self.name} worker shutdown is still in progress"
            started = self._started
            stopping = self._stopping
            stop_set = self._stop_event.is_set()
            thread_alive = self._thread is not None and self._thread.is_alive()
        with self._lock:
            if self._error is not None:
                return self._error
            if started and not stopping and not stop_set and not thread_alive:
                self._error = f"Camera {self.name} worker thread died unexpectedly"
                return self._error
            return None

    def clear_error(self) -> None:
        with self._lifecycle_lock:
            if (
                self._stopping
                or self._source_starting_gen is not None
                or self._source_stopping_gen is not None
                or (self._thread is not None and self._thread.is_alive() and self._stop_event.is_set())
            ):
                raise RuntimeError(
                    f"Cannot clear CameraSampler({self.name}) error while previous thread, source.start(), "
                    "or source.stop() is still active"
                )
            self._shutdown_error = None
        with self._lock:
            self._error = None

    def _run_loop(self, stop_event: threading.Event) -> None:
        while not stop_event.is_set():
            try:
                color, depth, source_unix = self.source.read_frame()
                if color is None or (self.source.save_depth and depth is None):
                    continue
                src_ts = float(source_unix)
                if not math.isfinite(src_ts) or src_ts < 0.0:
                    raise ValueError(f"Camera {self.name}: invalid non-finite or negative timestamp {src_ts}")
                if self._last_source_unix is not None:
                    if src_ts == self._last_source_unix:
                        # Duplicate timestamp: do not refresh recv_monotonic.
                        continue
                    if src_ts < self._last_source_unix:
                        raise ValueError(
                            f"Camera {self.name}: regressive frame timestamp {src_ts:.6f} < {self._last_source_unix:.6f}"
                        )
                self._last_source_unix = src_ts
                # Freeze arrays read-only so servo/recorder can safely share reference without copying on servo path.
                color_arr = np.asarray(color)
                if color_arr.flags.writeable:
                    color_arr = color_arr.copy()
                    color_arr.setflags(write=False)
                depth_arr = None
                if depth is not None:
                    depth_arr = np.asarray(depth)
                    if depth_arr.flags.writeable:
                        depth_arr = depth_arr.copy()
                        depth_arr.setflags(write=False)
                now_m = self._clock_monotonic()
                with self._lock:
                    self._seq += 1
                    self._latest = CameraFrameRef(
                        name=self.name,
                        color=color_arr,
                        depth=depth_arr,
                        source_unix=src_ts,
                        recv_monotonic=now_m,
                        seq=self._seq,
                    )
            except BaseException as exc:
                reason = f"Camera {self.name} worker crash: {type(exc).__name__}: {exc}"
                with self._lock:
                    if self._error is None:
                        self._error = reason
                if self._on_fault is not None:
                    self._on_fault(reason)
                return


class CameraHub:
    """Manages multiple background camera samplers and provides zero-copy snapshot references."""

    def __init__(
        self,
        sources: list[CameraSource],
        *,
        on_fault: Callable[[str], None] | None = None,
        clock_monotonic: Callable[[], float] = time.monotonic,
        clock_wall: Callable[[], float] = time.time,
    ) -> None:
        names = [src.name for src in sources]
        if len(set(names)) != len(names):
            raise ValueError("Camera source names must be unique")
        self._clock_monotonic = clock_monotonic
        self._clock_wall = clock_wall
        self._samplers = [
            CameraSampler(src, on_fault=on_fault, clock_monotonic=clock_monotonic) for src in sources
        ]

    def start(self) -> None:
        started: list[CameraSampler] = []
        try:
            for sampler in self._samplers:
                sampler.start()
                started.append(sampler)
        except BaseException:
            for sampler in reversed(started):
                try:
                    sampler.stop()
                except Exception:
                    pass
            raise

    def stop(self, timeout_s: float = 2.0) -> None:
        errors: list[str] = []
        for sampler in self._samplers:
            try:
                sampler.stop(timeout_s=timeout_s)
            except Exception as exc:
                errors.append(f"camera[{sampler.name}]: {exc}")
        if errors:
            raise RuntimeError("; ".join(errors))

    def clear_error(self) -> None:
        errors: list[str] = []
        for sampler in self._samplers:
            try:
                sampler.clear_error()
            except Exception as exc:
                errors.append(f"camera[{sampler.name}]: {exc}")
        if errors:
            raise RuntimeError("; ".join(errors))

    def metadata(self) -> list[dict[str, Any]]:
        return [s.source.metadata() for s in self._samplers]

    def check_health(self) -> str | None:
        for sampler in self._samplers:
            err = sampler.check_health()
            if err is not None:
                return err
        return None

    def snapshot_refs(
        self,
        stale_s: float,
        now_monotonic: float | None = None,
        now_wall: float | None = None,
    ) -> dict[str, CameraFrameRef]:
        refs: dict[str, CameraFrameRef] = {}
        for sampler in self._samplers:
            err = sampler.check_health()
            if err is not None:
                raise RuntimeError(err)
            ref = sampler.latest_ref()
            if ref is None:
                raise RuntimeError(f"Camera {sampler.name}: no frame available yet")
            now_m = self._clock_monotonic() if now_monotonic is None else float(now_monotonic)
            now_w = self._clock_wall() if now_wall is None else float(now_wall)
            mono_age = now_m - ref.recv_monotonic
            wall_age = now_w - ref.source_unix
            if not 0.0 <= mono_age < stale_s or not -0.05 <= wall_age < stale_s:
                raise RuntimeError(
                    f"Camera {sampler.name}: frame stale (mono_age={mono_age:.4f}s, wall_age={wall_age:.4f}s)"
                )
            refs[sampler.name] = ref
        return refs


class AsyncRecorder:
    """Bounded non-blocking recorder writing episode metadata + JSONL telemetry + images off-thread.

    - Servo path calls enqueue_nowait() ONLY.
    - Queue overflow or worker failure latches explicit fault; NEVER silently drops frames.
    - Does NOT write per-cycle synchronous JSON files.
    """

    def __init__(
        self,
        output_dir: Path,
        *,
        maxsize: int = 64,
        on_fault: Callable[[str], None] | None = None,
        write_delay_s: float = 0.0,
        fail_after_writes: int | None = None,
    ) -> None:
        if maxsize < 1:
            raise ValueError("AsyncRecorder maxsize must be >= 1")
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._queue: queue.Queue[dict[str, Any] | None] = queue.Queue(maxsize=maxsize)
        self._on_fault = on_fault
        self._write_delay_s = float(write_delay_s)
        self._fail_after_writes = fail_after_writes

        self._lock = threading.Lock()
        self._worker_error: str | None = None
        self._episode_index: int = -1
        self._written_records: int = 0  # Records passed to stream.write() (user-space buffer)
        self._buffered_records: int = 0
        self._flushed_records: int = 0  # Records confirmed flushed via stream.flush() (not fsync)
        self._unflushed_by_ep: dict[int, int] = {}
        self._close_errors: list[str] = []
        self._enqueued_records: int = 0
        self._streams: dict[int, Any] = {}
        self._episode_dirs: dict[int, Path] = {}
        self._closed = False
        self._thread_timed_out = False
        self._thread = threading.Thread(target=self._run_loop, name="teleop_v2_recorder", daemon=True)
        self._thread.start()

    def set_fault_callback(self, callback: Callable[[str], None] | None) -> None:
        with self._lock:
            self._on_fault = callback

    def _latch_recorder_error(self, reason: str) -> None:
        with self._lock:
            if self._worker_error is None:
                self._worker_error = reason
            elif reason not in self._worker_error:
                self._worker_error = f"{self._worker_error}; {reason}"
            cb = self._on_fault
        if cb is not None:
            try:
                cb(reason)
            except Exception:
                pass

    def check_health(self) -> str | None:
        with self._lock:
            if self._worker_error is not None:
                return self._worker_error
            if not self._closed and not self._thread.is_alive():
                self._worker_error = "Recorder worker thread died unexpectedly"
                return self._worker_error
            return None

    @property
    def written_records(self) -> int:
        """Records written to the Python buffered stream (NOT guaranteed flushed or fsynced)."""
        with self._lock:
            return self._written_records

    @property
    def buffered_records(self) -> int:
        """Records passed to stream.write() in user-space buffer (NOT guaranteed flushed)."""
        with self._lock:
            return self._buffered_records

    @property
    def flushed_records(self) -> int:
        """Records passed to a successful stream.flush() into OS cache (NOT fsync/power-loss durable)."""
        with self._lock:
            return self._flushed_records

    @property
    def enqueued_records(self) -> int:
        """Records accepted into the bounded in-memory recorder queue."""
        with self._lock:
            return self._enqueued_records

    @property
    def close_errors(self) -> tuple[str, ...]:
        with self._lock:
            return tuple(self._close_errors)

    def stats(self) -> dict[str, Any]:
        with self._lock:
            unflushed = sum(self._unflushed_by_ep.values())
            return {
                "enqueued_records": self._enqueued_records,
                "buffered_records": self._buffered_records,
                "flushed_records": self._flushed_records,
                "unflushed_buffered_records": unflushed,
                "close_errors": list(self._close_errors),
                "health_error": self._worker_error,
                "durability_note": (
                    "flushed_records counts successful stream.flush() to OS buffer only; "
                    "does NOT imply fsync or power-loss durability"
                ),
            }

    def start_episode(self, metadata: dict[str, Any]) -> int:
        err = self.check_health()
        if err is not None:
            raise RuntimeError(err)
        with self._lock:
            if self._closed:
                raise RuntimeError("Recorder is closed")
            self._episode_index += 1
            ep = self._episode_index
            ep_dir = self.output_dir / f"episode_{ep}"
            ep_dir.mkdir(parents=True, exist_ok=True)
            self._episode_dirs[ep] = ep_dir
        meta_path = ep_dir / "episode_meta.json"
        payload = dict(metadata)
        payload["episode"] = ep
        meta_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        return ep

    def enqueue_nowait(self, record: dict[str, Any]) -> None:
        with self._lock:
            if self._closed:
                raise RuntimeError("Recorder is closed")
        err = self.check_health()
        if err is not None:
            raise RuntimeError(err)
        try:
            self._queue.put_nowait(record)
            with self._lock:
                self._enqueued_records += 1
        except queue.Full:
            reason = f"Recorder queue full (maxsize={self._queue.maxsize}); refusing silent frame drop"
            with self._lock:
                if self._worker_error is None:
                    self._worker_error = reason
                cb = self._on_fault
            if cb is not None:
                cb(reason)
            raise

    def _run_loop(self) -> None:
        try:
            while True:
                item = self._queue.get()
                if item is None:
                    break
                if self._write_delay_s > 0.0:
                    time.sleep(self._write_delay_s)
                if self._fail_after_writes is not None and self._buffered_records >= self._fail_after_writes:
                    raise IOError("Injected recorder disk failure")
                self._write_record(item)
        except BaseException as exc:
            reason = f"Recorder worker failed: {type(exc).__name__}: {exc}"
            self._latch_recorder_error(reason)
        finally:
            self._close_streams()

    def _flush_and_close_stream(self, ep: int, stream: Any) -> list[str]:
        """Flush then close one episode stream, collecting BOTH errors without swallowing."""
        errs: list[str] = []
        try:
            stream.flush()
            with self._lock:
                self._flushed_records += self._unflushed_by_ep.pop(ep, 0)
        except Exception as exc:
            errs.append(f"episode {ep} telemetry flush failed: {type(exc).__name__}: {exc}")
        try:
            stream.close()
        except Exception as exc:
            errs.append(f"episode {ep} telemetry close failed: {type(exc).__name__}: {exc}")
        return errs

    def _write_record(self, item: dict[str, Any]) -> None:
        ep = int(item["episode"])
        frame = int(item["frame"])
        with self._lock:
            ep_dir = self._episode_dirs.get(ep)
        if ep_dir is None:
            ep_dir = self.output_dir / f"episode_{ep}"
            ep_dir.mkdir(parents=True, exist_ok=True)
            with self._lock:
                self._episode_dirs[ep] = ep_dir

        camera_refs: dict[str, CameraFrameRef] = item.get("camera_refs") or {}
        camera_meta: dict[str, dict[str, Any]] = {}
        for cam_name, ref in camera_refs.items():
            cam_dir = ep_dir / "cameras" / cam_name
            cam_dir.mkdir(parents=True, exist_ok=True)
            color_path = cam_dir / f"{frame:06d}_color.npy"
            np.save(str(color_path), ref.color)
            depth_rel = None
            if ref.depth is not None:
                depth_path = cam_dir / f"{frame:06d}_depth.npy"
                np.save(str(depth_path), ref.depth)
                depth_rel = str(depth_path.relative_to(ep_dir))
            camera_meta[cam_name] = {
                "source_unix": ref.source_unix,
                "recv_monotonic": ref.recv_monotonic,
                "seq": ref.seq,
                "color_file": str(color_path.relative_to(ep_dir)),
                "depth_file": depth_rel,
            }

        row = {k: v for k, v in item.items() if k != "camera_refs"}
        row["cameras"] = camera_meta
        stamps = [ref.source_unix for ref in camera_refs.values()]
        row["camera_sync"] = {
            "method": "latest_fresh_frames_at_record_tick; not hardware exposure synchronization",
            "camera_count": len(stamps),
            "pair_skew_s": max(stamps) - min(stamps) if stamps else None,
            "offset_from_record_s": {name: ref.source_unix - float(item["record_unix"])
                                     for name, ref in camera_refs.items()},
        }

        # Flush and close ALL previous episode streams when advancing to a newer episode.
        # Even if one older stream fails, attempt to close the rest, then propagate the error.
        rollover_errors: list[str] = []
        with self._lock:
            old_eps = sorted(k for k in self._streams if k < ep)
            old_pairs = [(old_ep, self._streams.pop(old_ep)) for old_ep in old_eps]
        for old_ep, old_stream in old_pairs:
            rollover_errors.extend(self._flush_and_close_stream(old_ep, old_stream))
        if rollover_errors:
            with self._lock:
                self._close_errors.extend(rollover_errors)
            raise OSError("; ".join(rollover_errors))

        with self._lock:
            stream = self._streams.get(ep)
        if stream is None:
            stream = (ep_dir / "telemetry.jsonl").open("a", encoding="utf-8", buffering=65536)
            with self._lock:
                self._streams[ep] = stream
        stream.write(json.dumps(row, separators=(",", ":")) + "\n")
        with self._lock:
            self._buffered_records += 1
            self._written_records += 1
            self._unflushed_by_ep[ep] = self._unflushed_by_ep.get(ep, 0) + 1
        if frame % 10 == 0:
            stream.flush()
            with self._lock:
                self._flushed_records += self._unflushed_by_ep.get(ep, 0)
                self._unflushed_by_ep[ep] = 0

    def _close_streams(self) -> list[str]:
        with self._lock:
            items = sorted(self._streams.items(), key=lambda kv: kv[0])
            self._streams.clear()
        errors: list[str] = []
        for ep, stream in items:
            errors.extend(self._flush_and_close_stream(ep, stream))
        if errors:
            with self._lock:
                self._close_errors.extend(errors)
            self._latch_recorder_error("; ".join(errors))
        return errors

    def close(self, timeout_s: float = 5.0) -> None:
        with self._lock:
            self._closed = True
        if self._thread.is_alive():
            try:
                self._queue.put(None, timeout=timeout_s)
            except queue.Full:
                pass
            self._thread.join(timeout=timeout_s)
        if self._thread.is_alive():
            msg = (
                f"Recorder worker did not finish before close timeout ({timeout_s:.2f}s); "
                "retaining thread handle and skipping unsafe cross-thread stream close"
            )
            with self._lock:
                self._thread_timed_out = True
            self._latch_recorder_error(msg)
            raise TimeoutError(msg)
        self._close_streams()
        err = self.check_health()
        if err is not None:
            raise RuntimeError(err)


class UdpStatePublisher:
    """Non-blocking loopback UDP publisher for decoupled external data collectors.

    The 125 Hz servo thread only swaps a latest-payload pointer (never serializes JSON
    or blocks on sockets). A background daemon thread transmits compact JSON datagrams
    to 127.0.0.1:<port> and silently ignores missing receivers.
    """

    def __init__(self, host: str = "127.0.0.1", port: int = 18765) -> None:
        if host not in ("127.0.0.1", "localhost"):
            raise ValueError("UdpStatePublisher only binds loopback (127.0.0.1 / localhost)")
        if not isinstance(port, int) or isinstance(port, bool) or not 1 <= port <= 65535:
            raise ValueError(f"UDP port must be in 1..65535, got {port!r}")
        self.host = host
        self.port = port
        self._lock = threading.Lock()
        self._latest: dict[str, Any] | None = None
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self.sent_packets: int = 0
        self.skipped_offers: int = 0

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)
        self._thread = threading.Thread(target=self._run_loop, name="teleop_v2_udp_state", daemon=True)
        self._thread.start()

    def offer_nowait(self, payload: dict[str, Any]) -> None:
        if not self._lock.acquire(blocking=False):
            self.skipped_offers += 1
            return
        try:
            self._latest = payload
        finally:
            self._lock.release()
        self._wake.set()

    def _run_loop(self) -> None:
        dest = (self.host, self.port)
        while not self._stop.is_set():
            self._wake.wait(timeout=0.05)
            self._wake.clear()
            with self._lock:
                payload = self._latest
                self._latest = None
            if payload is None or self._sock is None:
                continue
            try:
                raw = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode("utf-8")
                self._sock.sendto(raw, dest)
                self.sent_packets += 1
            except (OSError, ValueError, TypeError):
                pass

    def close(self) -> None:
        self._stop.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
