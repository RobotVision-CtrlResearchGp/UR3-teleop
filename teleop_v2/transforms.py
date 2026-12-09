"""SO(3)/SE(3) rigid-body transforms with strict validation and pi-safe log/exp."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np


def finite_vector(values: Sequence[float], length: int, name: str) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float64)
    if arr.shape != (length,) or not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} must be a finite {length}-vector")
    return arr.copy()


def finite_six(values: Sequence[float], name: str = "joints") -> tuple[float, ...]:
    arr = finite_vector(values, 6, name)
    return tuple(float(v) for v in arr)


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def validate_rotation_matrix(matrix: Sequence[Sequence[float]] | np.ndarray, tol: float = 1e-5) -> np.ndarray:
    """Validate that a 3x3 matrix is finite and belongs to SO(3) (proper rotation)."""
    rot = np.asarray(matrix, dtype=np.float64)
    if rot.shape != (3, 3) or not np.all(np.isfinite(rot)):
        raise ValueError("Rotation matrix must be finite 3x3")
    ortho_err = float(np.linalg.norm(rot.T @ rot - np.eye(3), ord="fro"))
    det = float(np.linalg.det(rot))
    if ortho_err > tol or abs(det - 1.0) > tol:
        raise ValueError(
            f"Matrix is not a proper SO(3) rotation (ortho_err={ortho_err:.3e}, det={det:.6f})"
        )
    return rot.copy()


def normalize_quaternion_xyzw(
    quat_xyzw: Sequence[float],
    norm_tol: float = 1e-2,
) -> np.ndarray:
    """Validate finite near-unit quaternion in xyzw order and return normalized array."""
    q = finite_vector(quat_xyzw, 4, "quaternion_xyzw")
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm < 1e-9 or abs(norm - 1.0) > norm_tol:
        raise ValueError(
            f"Invalid quaternion_xyzw norm={norm:.6g} (must be unit within tol={norm_tol})"
        )
    return q / norm


def quat_xyzw_to_rot(quat_xyzw: Sequence[float], norm_tol: float = 1e-2) -> np.ndarray:
    """Convert unit quaternion (x, y, z, w) to 3x3 SO(3) rotation matrix.

    Invariant under double-cover sign flip: q and -q yield the exact same matrix.
    """
    x, y, z, w = normalize_quaternion_xyzw(quat_xyzw, norm_tol=norm_tol)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    rot = np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )
    return validate_rotation_matrix(rot, tol=1e-6)


def rot_to_quat_xyzw(rot: np.ndarray, reference_xyzw: Sequence[float] | None = None) -> np.ndarray:
    """Convert 3x3 SO(3) rotation matrix to unit quaternion (x, y, z, w) via Shepperd's method."""
    r = validate_rotation_matrix(rot, tol=1e-4)
    trace = r[0, 0] + r[1, 1] + r[2, 2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=np.float64)
    q /= np.linalg.norm(q)
    if reference_xyzw is not None:
        ref = normalize_quaternion_xyzw(reference_xyzw)
        if float(np.dot(q, ref)) < 0.0:
            q = -q
    elif q[3] < 0.0:
        q = -q
    return q


def rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis XYZ (extrinsic roll-pitch-yaw) rotation matrix: Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    for val in (roll, pitch, yaw):
        if not math.isfinite(val):
            raise ValueError("RPY angles must be finite radians")
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def axis_angle_to_rot(axis: Sequence[float], angle: float) -> np.ndarray:
    """Rodrigues rotation matrix for unit axis and angle (radians)."""
    if not math.isfinite(angle):
        raise ValueError("Rotation angle must be finite")
    a = finite_vector(axis, 3, "axis")
    norm = float(np.linalg.norm(a))
    if norm < 1e-12:
        raise ValueError("Rotation axis must be non-zero")
    u = a / norm
    c = math.cos(angle)
    s = math.sin(angle)
    k = np.array(
        [[0.0, -u[2], u[1]], [u[2], 0.0, -u[0]], [-u[1], u[0], 0.0]],
        dtype=np.float64,
    )
    return np.eye(3) + s * k + (1.0 - c) * (k @ k)


def rotvec_to_rot(rotvec: Sequence[float]) -> np.ndarray:
    """Convert UR rotation vector (axis * angle in radians) to 3x3 SO(3) matrix."""
    v = finite_vector(rotvec, 3, "rotvec")
    angle = float(np.linalg.norm(v))
    if angle < 1e-12:
        # First-order skew approximation matches Rodrigues to O(angle^2) < 1e-24
        return np.eye(3) + np.array(
            [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]],
            dtype=np.float64,
        )
    return axis_angle_to_rot(v / angle, angle)


def rot_to_rotvec(rot: np.ndarray) -> np.ndarray:
    """SO(3) logarithm: convert 3x3 rotation matrix to rotation vector (radians), stable at 0 and pi."""
    r = validate_rotation_matrix(rot, tol=1e-4)
    trace = float(np.trace(r))
    cos_theta = max(-1.0, min(1.0, 0.5 * (trace - 1.0)))
    theta = math.acos(cos_theta)

    if theta < 1e-7:
        # Small-angle Taylor expansion: log(R) ≈ 0.5 * (R - R^T) / (1 - theta^2/6)
        vee = 0.5 * np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]], dtype=np.float64)
        scale = 1.0 + (theta * theta) / 6.0
        return scale * vee

    if math.pi - theta < 1e-4:
        # Near pi: extract unit axis from unit quaternion (Shepperd's method avoids sin(theta)->0 division).
        q = rot_to_quat_xyzw(r)
        # Ensure w >= 0 so angle in [0, pi].
        if q[3] < 0.0:
            q = -q
        vec = q[:3]
        vec_norm = float(np.linalg.norm(vec))
        if vec_norm < 1e-12:
            return np.zeros(3, dtype=np.float64)
        axis = vec / vec_norm
        angle = 2.0 * math.atan2(vec_norm, q[3])
        return axis * angle

    factor = theta / (2.0 * math.sin(theta))
    return factor * np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]], dtype=np.float64)


def rotation_error_rad(r_target: np.ndarray, r_actual: np.ndarray) -> float:
    """Geodesic angular distance in [0, pi] radians between two SO(3) rotations."""
    r_err = validate_rotation_matrix(r_target, tol=1e-4) @ validate_rotation_matrix(r_actual, tol=1e-4).T
    return float(np.linalg.norm(rot_to_rotvec(r_err)))


def make_transform(rot: np.ndarray, pos: Sequence[float]) -> np.ndarray:
    """Build 4x4 SE(3) homogeneous transform from 3x3 rotation and 3-vector position (meters)."""
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = validate_rotation_matrix(rot, tol=1e-5)
    t[:3, 3] = finite_vector(pos, 3, "position_m")
    return t


def invert_transform(t: np.ndarray) -> np.ndarray:
    """Analytical inverse of a 4x4 rigid SE(3) transform."""
    rot = validate_rotation_matrix(t[:3, :3], tol=1e-5)
    pos = finite_vector(t[:3, 3], 3, "position_m")
    inv = np.eye(4, dtype=np.float64)
    inv[:3, :3] = rot.T
    inv[:3, 3] = -(rot.T @ pos)
    return inv


def normalize_frame_id(frame_id: str) -> str:
    """Normalize optional leading slash in ROS frame IDs for comparison."""
    if not isinstance(frame_id, str) or not frame_id.strip():
        raise ValueError("frame_id must be a non-empty string")
    return frame_id.strip().lstrip("/")


@dataclass(frozen=True)
class PoseSE3:
    """Validated rigid pose with position in meters and proper SO(3) rotation."""

    position_m: tuple[float, float, float]
    quaternion_xyzw: tuple[float, float, float, float]
    frame_id: str = "base"

    def __post_init__(self) -> None:
        pos = finite_vector(self.position_m, 3, "position_m")
        q = normalize_quaternion_xyzw(self.quaternion_xyzw)
        object.__setattr__(self, "position_m", (float(pos[0]), float(pos[1]), float(pos[2])))
        object.__setattr__(self, "quaternion_xyzw", (float(q[0]), float(q[1]), float(q[2]), float(q[3])))
        if not isinstance(self.frame_id, str) or not self.frame_id.strip():
            raise ValueError("PoseSE3.frame_id must be a non-empty string")

    @property
    def position_vec(self) -> np.ndarray:
        return np.array(self.position_m, dtype=np.float64)

    @property
    def rotation_matrix(self) -> np.ndarray:
        return quat_xyzw_to_rot(self.quaternion_xyzw)

    @property
    def rotvec(self) -> np.ndarray:
        return rot_to_rotvec(self.rotation_matrix)

    @property
    def matrix(self) -> np.ndarray:
        return make_transform(self.rotation_matrix, self.position_vec)

    @classmethod
    def from_matrix(
        cls,
        matrix: np.ndarray,
        frame_id: str = "base",
        reference_xyzw: Sequence[float] | None = None,
    ) -> "PoseSE3":
        mat = np.asarray(matrix, dtype=np.float64)
        if mat.shape != (4, 4) or not np.all(np.isfinite(mat)):
            raise ValueError("SE(3) transform must be a finite 4x4 matrix")
        if not np.allclose(mat[3, :], (0.0, 0.0, 0.0, 1.0), atol=1e-6):
            raise ValueError(f"SE(3) bottom row must be [0, 0, 0, 1], got {mat[3, :].tolist()}")
        pos = finite_vector(mat[:3, 3], 3, "position_m")
        q = rot_to_quat_xyzw(mat[:3, :3], reference_xyzw=reference_xyzw)
        return cls(
            position_m=(float(pos[0]), float(pos[1]), float(pos[2])),
            quaternion_xyzw=(float(q[0]), float(q[1]), float(q[2]), float(q[3])),
            frame_id=frame_id,
        )

    @classmethod
    def from_position_rot(
        cls,
        position_m: Sequence[float],
        rot: np.ndarray,
        frame_id: str = "base",
        reference_xyzw: Sequence[float] | None = None,
    ) -> "PoseSE3":
        pos = finite_vector(position_m, 3, "position_m")
        q = rot_to_quat_xyzw(rot, reference_xyzw=reference_xyzw)
        return cls(
            position_m=(float(pos[0]), float(pos[1]), float(pos[2])),
            quaternion_xyzw=(float(q[0]), float(q[1]), float(q[2]), float(q[3])),
            frame_id=frame_id,
        )

    @classmethod
    def from_ur_tcp_rotvec(cls, pose6: Sequence[float], frame_id: str = "base") -> "PoseSE3":
        """Build PoseSE3 from UR [x, y, z, rx, ry, rz] (meters, axis-angle radians)."""
        vec = finite_vector(pose6, 6, "ur_tcp_pose")
        rot = rotvec_to_rot(vec[3:6])
        return cls.from_position_rot(vec[:3], rot, frame_id=frame_id)

    @classmethod
    def from_touch_pose(
        cls,
        position: Sequence[float],
        quaternion_xyzw: Sequence[float],
        units: str = "m",
        frame_id: str = "/map",
    ) -> "PoseSE3":
        """Construct validated Touch PoseSE3 with explicit unit conversion ('m' or 'mm')."""
        pos = finite_vector(position, 3, "touch_position")
        if units == "mm":
            pos = pos / 1000.0
        elif units != "m":
            raise ValueError(f"Touch pose units must be 'm' or 'mm', got {units!r}")
        return cls(
            position_m=(float(pos[0]), float(pos[1]), float(pos[2])),
            quaternion_xyzw=tuple(float(v) for v in normalize_quaternion_xyzw(quaternion_xyzw)),
            frame_id=frame_id,
        )

    def to_ur_tcp_rotvec(self) -> tuple[float, float, float, float, float, float]:
        rv = self.rotvec
        return (
            self.position_m[0],
            self.position_m[1],
            self.position_m[2],
            float(rv[0]),
            float(rv[1]),
            float(rv[2]),
        )

    def to_dict(self) -> dict[str, object]:
        return {
            "position_m": list(self.position_m),
            "quaternion_xyzw": list(self.quaternion_xyzw),
            "frame_id": self.frame_id,
        }
