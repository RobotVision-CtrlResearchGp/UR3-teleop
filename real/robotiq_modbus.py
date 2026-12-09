"""Robotiq RTU: bounded CRC read recovery; no activation or motion retries."""
from dataclasses import dataclass, asdict
import math
import threading
import time

class GripperNotReadyError(RuntimeError):
    pass


@dataclass(frozen=True)
class GripperStatus:
    activated: int
    activation_status: int
    go_to: int
    object_status: int
    fault: int
    requested_position: int
    actual_position: int
    motor_current_ma: int

    @property
    def ready(self):
        return self.activated == 1 and self.activation_status == 3 and self.fault == 0


def byte_value(value, name):
    number = float(value)
    if not math.isfinite(number) or not number.is_integer() or not 0 <= number <= 255:
        raise ValueError(f"{name} must be an integer raw value in [0,255], not SI units.")
    return int(number)


class RobotiqModbusGripper:
    # Keep two status attempts below the guarded controller's 0.30 s freshness
    # threshold. Each serial read/write is bounded at 0.05 s; reject late data.
    STATUS_READ_BUDGET_S = .20
    SERIAL_TIMEOUT_S = .05

    def __init__(self, port, slave_id=9, baudrate=115200, open_position=0,
                 closed_position=255, speed=30, force=20,
                 timeout_s=15.0):
        if not port:
            raise ValueError("USB gripper requires gripper_serial_port.")
        if not 1 <= int(slave_id) <= 247 or int(baudrate) <= 0:
            raise ValueError("Invalid Modbus slave ID or baud rate.")
        self.port, self.slave_id, self.baudrate = str(port), int(slave_id), int(baudrate)
        self.open_position = byte_value(open_position, "open_position")
        self.closed_position = byte_value(closed_position, "closed_position")
        if self.open_position >= self.closed_position:
            raise ValueError("open_position must be less than closed_position.")
        self.timeout_s = float(timeout_s)
        if not math.isfinite(self.timeout_s) or self.timeout_s <= 0:
            raise ValueError("Timeout must be finite and positive.")
        self.speed, self.force = byte_value(speed, "speed"), byte_value(force, "force")
        self._device = None
        self._io_lock = threading.RLock()
        self._command_lock = threading.Lock()
        self._cancel = threading.Event()
        self.communication_stats = dict(status_reads=0, crc_errors=0,
                                        recovered_reads=0, failed_reads=0)
        self.last_status_read_s = None

    def connect(self):
        with self._io_lock:
            if self._device is not None:
                return
            import minimalmodbus
            import serial

            # Set exclusivity before opening; never share a serial bus with another controller.
            port = serial.Serial(port=None, baudrate=self.baudrate, bytesize=8,
                                 parity="N", stopbits=1, timeout=self.SERIAL_TIMEOUT_S,
                                 write_timeout=self.SERIAL_TIMEOUT_S, exclusive=True)
            try:
                port.port = self.port
                port.open()
                self._device = minimalmodbus.Instrument(port, self.slave_id,
                                                       mode=minimalmodbus.MODE_RTU)
                self.read_status()
            except BaseException:
                port.close()
                self._device = None
                raise

    def disconnect(self):
        self._cancel.set()
        with self._io_lock:
            if self._device is not None:
                try:
                    self._device.serial.close()
                finally:
                    self._device = None

    def _require_device(self):
        if self._device is None:
            raise RuntimeError("USB gripper is not connected.")
        return self._device

    def read_status(self):
        import minimalmodbus
        with self._io_lock:
            started = time.monotonic()
            self.communication_stats['status_reads'] += 1
            try:
                for attempt in range(2):
                    try:
                        words = self._require_device().read_registers(2000, 3, functioncode=3)
                    except minimalmodbus.InvalidResponseError as exc:
                        # A corrupt response is never decoded or published. Only
                        # FC03 is repeated, never activation, stop or move writes.
                        if 'Checksum error' not in str(exc):
                            raise
                        self.communication_stats['crc_errors'] += 1
                        if attempt == 1 or time.monotonic()-started >= self.STATUS_READ_BUDGET_S/2:
                            raise
                        continue
                    if time.monotonic()-started > self.STATUS_READ_BUDGET_S:
                        raise TimeoutError('Status response exceeded the 0.20 s freshness budget')
                    if attempt:
                        self.communication_stats['recovered_reads'] += 1
                    break
            except BaseException:
                self.communication_stats['failed_reads'] += 1
                raise
            finally:
                self.last_status_read_s = time.monotonic()-started
        data = b"".join(int(word).to_bytes(2, "big") for word in words)
        if len(data) != 6:
            raise RuntimeError("Incomplete Robotiq status response.")
        return GripperStatus(data[0] & 1, (data[0] >> 4) & 3, (data[0] >> 3) & 1,
                             (data[0] >> 6) & 3, data[2] & 15, data[3], data[4], data[5] * 10)

    def require_ready(self):
        state = self.read_status()
        if not state.ready:
            raise GripperNotReadyError(
                f"USB gripper not ready (activation={state.activation_status}, fault=0x{state.fault:02X}). "
                "No activation/reset was sent. Inspect the gripper before explicitly activating it."
            )
        return state

    def get_current_position(self):
        # Preserve the raw encoder units used by the existing recorded datasets.
        return self.read_status().actual_position

    def is_active(self):
        return self.read_status().ready

    def _write(self, action, position=0, speed=None, force=None):
        with self._io_lock:
            self._require_device().write_registers(1000, [action << 8, position,
                ((self.speed if speed is None else speed) << 8) | (self.force if force is None else force)])

    def _wait(self, predicate, activation=False):
        deadline = time.monotonic() + self.timeout_s
        while time.monotonic() < deadline:
            if self._cancel.is_set():
                raise RuntimeError("USB gripper command cancelled.")
            state = self.read_status()
            if state.fault not in ((0, 5, 7, 9) if activation else (0,)):
                raise RuntimeError(f"Robotiq fault 0x{state.fault:02X}: {asdict(state)}")
            if predicate(state):
                return state
            time.sleep(.05)
        raise TimeoutError("USB gripper command timed out; no automatic retry.")

    def activate(self):
        """Explicit activation may move fingers; never called by connect or move."""
        with self._command_lock:
            initial = self.read_status()
            if initial.ready:
                return initial
            if initial.fault not in (0, 5, 7, 9):
                raise GripperNotReadyError(f"Inspect Robotiq fault 0x{initial.fault:02X} before activation.")
            self._cancel.clear()
            try:
                self._write(0)
                self._wait(lambda s: not s.activated, activation=True)
                self._write(1)
                return self._wait(lambda s: s.ready, activation=True)
            except BaseException:
                self._stop_best_effort()
                raise

    def move(self, position, speed=None, force=None):
        """Send a raw-position target without waiting for finger motion to finish."""
        position = byte_value(position, "position")
        position = min(self.closed_position, max(self.open_position, position))
        speed = self.speed if speed is None else byte_value(speed, "speed")
        force = self.force if force is None else byte_value(force, "force")
        with self._command_lock:
            self.require_ready()
            self._cancel.clear()
            self._write(9, position, speed, force)
        return True, position

    def move_and_wait_for_pos(self, position, speed=None, force=None):
        """Compatibility helper for blocking UR_Robot grasp methods, not teleop callbacks."""
        try:
            _, target = self.move(position, speed, force)
            result = self._wait(lambda s: s.ready and s.go_to == 1 and
                                s.requested_position == target and s.object_status != 0)
            return result.actual_position, result.object_status
        except BaseException:
            self._stop_best_effort()
            raise

    def stop(self):
        self._cancel.set()
        with self._io_lock:
            if self._device is None:
                return
            state = self.read_status()
            # A stop must never activate an inactive or unready gripper.
            if state.ready and state.go_to:
                self._write(1, state.requested_position)

    def _stop_best_effort(self):
        try:
            self.stop()
        except Exception:
            pass
