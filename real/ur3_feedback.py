"""Receive-only CB3 realtime feedback. No URScript, gripper or motion API."""
from dataclasses import dataclass
import math
import socket
import struct
import time

JOINT_NAMES = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
               'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
# Prefix through qd actual is shared by CB3 3.x realtime packets. Confirmed on
# URSoftware 3.15.8.106339: 1220-byte packets at 125 Hz (2026-11-23).
MIN_PACKET_SIZE = 348
MAX_PACKET_SIZE = 2000


@dataclass(frozen=True)
class JointFeedback:
    controller_time: float
    received_unix: float
    received_monotonic: float
    positions: tuple
    velocities: tuple
    targets: tuple
    tcp_pose: tuple | None = None  # UR base frame, metres + rotation vector radians.


def decode_packet(packet):
    if len(packet) < MIN_PACKET_SIZE:
        raise ValueError('Realtime packet lacks the six actual positions/velocities')
    size = struct.unpack_from('!I', packet)[0]
    if size != len(packet) or size > MAX_PACKET_SIZE:
        raise ValueError('Invalid realtime frame length')
    stamp = struct.unpack_from('!d', packet, 4)[0]
    target = struct.unpack_from('!6d', packet, 12)
    actual = struct.unpack_from('!6d', packet, 252)
    velocity = struct.unpack_from('!6d', packet, 300)
    if not all(math.isfinite(v) for v in (stamp, *target, *actual, *velocity)) or stamp < 0:
        raise ValueError('Invalid realtime joint feedback')
    return stamp, actual, velocity, target


def decode_tcp_pose(packet):
    """CB3 realtime Tool vector actual; older short joint-only frames omit it."""
    if len(packet) < 492:
        return None
    pose = struct.unpack_from('!6d', packet, 444)
    if not all(math.isfinite(v) for v in pose):
        raise ValueError('Invalid realtime TCP feedback')
    return pose


def rotvec_quaternion(vector):
    """UR axis-angle radians -> ROS quaternion xyzw (not roll/pitch/yaw)."""
    values = tuple(float(v) for v in vector)
    if len(values) != 3 or not all(math.isfinite(v) for v in values):
        raise ValueError('Expected three finite rotation-vector components')
    angle = math.hypot(*values)
    scale = .5 if angle < 1e-12 else math.sin(angle/2.)/angle
    return (*[v*scale for v in values], math.cos(angle/2.))


class FeedbackReader:
    def __init__(self, host, port=30013, timeout=1.0):
        # Restrict this tool to realtime feedback ports. 30013 is receive-only;
        # 30003 is supported for older installations, with no application writes.
        if port not in (30003, 30013):
            raise ValueError('Only realtime feedback ports 30013/30003 are supported')
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Feedback timeout must be finite and positive')
        self.host, self.port, self.timeout = host, port, timeout
        self.sock = None
        self.previous_time = None

    def __enter__(self):
        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        return self

    def __exit__(self, *exc):
        self.sock.close()

    def read(self):
        deadline = time.monotonic() + self.timeout

        def exact(count):
            result = bytearray()
            while len(result) < count:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('Realtime feedback frame timed out')
                self.sock.settimeout(remaining)
                part = self.sock.recv(count - len(result))
                if not part:
                    raise ConnectionError('Realtime feedback connection closed')
                result.extend(part)
            return bytes(result)

        header = exact(4)
        size = struct.unpack('!I', header)[0]
        if not MIN_PACKET_SIZE <= size <= MAX_PACKET_SIZE:
            raise ValueError(f'Unsupported realtime frame size: {size}')
        packet = header + exact(size - 4)
        stamp, q, qd, target = decode_packet(packet)
        tcp_pose = decode_tcp_pose(packet)
        if self.previous_time is not None and stamp <= self.previous_time:
            raise ValueError('Controller timestamp did not advance; stop the reader')
        self.previous_time = stamp
        return JointFeedback(stamp, time.time(), time.monotonic(), q, qd, target, tcp_pose)
