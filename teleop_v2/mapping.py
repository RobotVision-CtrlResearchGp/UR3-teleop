"""6D relative pose mapping (coupled pos+rot) and optional relative joint mapping."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np

from .config import (
    IDENTITY_ROT_3X3,
    MappingConfig,
    OMNI_STATE_ROT_TO_MAP_BASIS,
    TOUCH_JOINT_NAMES,
)
from .transforms import (
    PoseSE3,
    finite_six,
    normalize_frame_id,
    rot_to_rotvec,
    rotation_error_rad,
    validate_rotation_matrix,
    wrap_to_pi,
)


@dataclass(frozen=True)
class PoseAnchorSnapshot:
    """Immutable record of established 6D anchors for per-episode provenance."""

    touch_anchor: PoseSE3
    robot_anchor: PoseSE3
    r_align: tuple[tuple[float, float, float], ...]
    position_scale: float
    orientation_locked: bool
    clutch_engaged: bool
    touch_rot_basis: tuple[tuple[float, float, float], ...] = IDENTITY_ROT_3X3
    ballistic_scaling: bool = False
    min_position_scale: float = 0.45
    max_position_scale: float = 2.0

    def to_dict(self) -> dict[str, object]:
        return {
            "touch_anchor": self.touch_anchor.to_dict(),
            "robot_anchor": self.robot_anchor.to_dict(),
            "r_align": [list(row) for row in self.r_align],
            "touch_rot_basis": [list(row) for row in self.touch_rot_basis],
            "position_scale": self.position_scale,
            "ballistic_scaling": self.ballistic_scaling,
            "min_position_scale": self.min_position_scale,
            "max_position_scale": self.max_position_scale,
            "orientation_locked": self.orientation_locked,
            "clutch_engaged": self.clutch_engaged,
        }


class RelativePose6DMapper:
    """Coupled 6D relative Touch -> UR base pose mapper.

    Exact mapping equations:
      p_target = p_robot_anchor + scale * R_align @ (p_touch - p_touch_anchor)
      R_rot_eff = R_align @ R_touch_rot_basis
      R_target = R_rot_eff @ (R_touch @ R_touch_anchor.T) @ R_rot_eff.T @ R_robot_anchor

    Where `R_touch_rot_basis` converts angular increments from the Touch driver's
    published quaternion base frame into the Touch position (`/map`) frame before
    applying `R_align` (identity if consistent; `OMNI_STATE_ROT_TO_MAP_BASIS = Rx(+pi/2)`
    for this repo's `omni_state.cpp`).

    - No Euler angle addition.
    - Invariant to quaternion double-cover sign flip (q vs -q).
    - Independent orientation lock and clutch/re-anchor without jump.
    """

    def __init__(self, config: MappingConfig | None = None) -> None:
        self.config = config or MappingConfig()
        self.config.validate()
        self._r_align = validate_rotation_matrix(self.config.r_align)
        self._touch_rot_basis = validate_rotation_matrix(self.config.touch_rot_basis)
        self._r_rot_align = self._r_align @ self._touch_rot_basis
        self._touch_frame = normalize_frame_id(self.config.touch_pose_frame_id)
        self._ur_frame = normalize_frame_id(self.config.ur_tcp_frame_id)
        self._p_touch_anchor: np.ndarray | None = None
        self._r_touch_anchor: np.ndarray | None = None
        self._p_robot_anchor: np.ndarray | None = None
        self._r_robot_anchor: np.ndarray | None = None
        self._last_touch: PoseSE3 | None = None
        self._last_target: PoseSE3 | None = None
        self._last_touch_ts: float | None = None
        self._smoothed_speed_m_s: float = 0.0
        self._last_effective_scale: float = (
            float(self.config.min_position_scale)
            if self.config.ballistic_scaling
            else float(self.config.position_scale)
        )
        self._orientation_locked: bool = False
        self._locked_rot: np.ndarray | None = None
        self._clutch_engaged: bool = True

    @property
    def is_anchored(self) -> bool:
        return self._last_target is not None

    @property
    def orientation_locked(self) -> bool:
        return self._orientation_locked

    @property
    def clutch_engaged(self) -> bool:
        return self._clutch_engaged

    @property
    def last_target(self) -> PoseSE3 | None:
        return self._last_target

    @property
    def last_effective_scale(self) -> float:
        return self._last_effective_scale

    @property
    def smoothed_speed_m_s(self) -> float:
        return self._smoothed_speed_m_s

    def _default_scale(self) -> float:
        return (
            float(self.config.min_position_scale)
            if self.config.ballistic_scaling
            else float(self.config.position_scale)
        )

    def _ballistic_step(self, dp_touch: np.ndarray, source_ts: float | None) -> tuple[float, float]:
        """Pure pointer-acceleration gain k(v) and next EMA hand speed (m/s)."""
        dist = float(np.linalg.norm(dp_touch))
        if source_ts is not None and self._last_touch_ts is not None:
            dt = float(source_ts) - self._last_touch_ts
            if dt <= 1e-4:
                v_smooth = self._smoothed_speed_m_s
            elif dt > 0.25:
                v_smooth = 0.35 * (dist / dt)
            else:
                v_smooth = 0.35 * (dist / dt) + 0.65 * self._smoothed_speed_m_s
        else:
            v_smooth = self._smoothed_speed_m_s
        v_lo = float(self.config.ballistic_low_speed_m_s)
        v_hi = float(self.config.ballistic_high_speed_m_s)
        u = min(1.0, max(0.0, (v_smooth - v_lo) / (v_hi - v_lo)))
        s = u * u * (3.0 - 2.0 * u)
        k_min = float(self.config.min_position_scale)
        k_max = float(self.config.max_position_scale)
        return k_min + (k_max - k_min) * s, v_smooth

    def _check_touch_frame(self, touch_pose: PoseSE3) -> None:
        if normalize_frame_id(touch_pose.frame_id) != self._touch_frame:
            raise ValueError(
                f"Touch pose frame_id {touch_pose.frame_id!r} != configured {self.config.touch_pose_frame_id!r}"
            )

    def _check_robot_frame(self, robot_pose: PoseSE3) -> None:
        if normalize_frame_id(robot_pose.frame_id) != self._ur_frame:
            raise ValueError(
                f"Robot pose frame_id {robot_pose.frame_id!r} != configured {self.config.ur_tcp_frame_id!r}"
            )

    def reset(self) -> None:
        self._p_touch_anchor = None
        self._r_touch_anchor = None
        self._p_robot_anchor = None
        self._r_robot_anchor = None
        self._last_touch = None
        self._last_target = None
        self._last_touch_ts = None
        self._smoothed_speed_m_s = 0.0
        self._last_effective_scale = self._default_scale()
        self._orientation_locked = False
        self._locked_rot = None
        self._clutch_engaged = True

    def establish_neutral(
        self,
        touch_pose: PoseSE3,
        robot_pose: PoseSE3,
        *,
        source_ts: float | None = None,
    ) -> PoseSE3:
        """Anchor relative mapping at current measured robot pose and Touch pose (zero jump)."""
        self._check_touch_frame(touch_pose)
        self._check_robot_frame(robot_pose)
        self._p_touch_anchor = touch_pose.position_vec
        self._r_touch_anchor = touch_pose.rotation_matrix
        self._p_robot_anchor = robot_pose.position_vec
        self._r_robot_anchor = robot_pose.rotation_matrix
        self._last_touch = touch_pose
        self._last_target = robot_pose
        self._last_touch_ts = float(source_ts) if source_ts is not None else None
        self._smoothed_speed_m_s = 0.0
        self._last_effective_scale = self._default_scale()
        self._orientation_locked = False
        self._locked_rot = None
        self._clutch_engaged = True
        return robot_pose

    def anchor_snapshot(self) -> PoseAnchorSnapshot | None:
        if not self.is_anchored:
            return None
        assert self._p_touch_anchor is not None and self._r_touch_anchor is not None
        assert self._p_robot_anchor is not None and self._r_robot_anchor is not None
        return PoseAnchorSnapshot(
            touch_anchor=PoseSE3.from_position_rot(
                self._p_touch_anchor, self._r_touch_anchor, frame_id=self.config.touch_pose_frame_id
            ),
            robot_anchor=PoseSE3.from_position_rot(
                self._p_robot_anchor, self._r_robot_anchor, frame_id=self.config.ur_tcp_frame_id
            ),
            r_align=self.config.r_align,
            position_scale=self.config.position_scale,
            orientation_locked=self._orientation_locked,
            clutch_engaged=self._clutch_engaged,
            touch_rot_basis=self.config.touch_rot_basis,
            ballistic_scaling=self.config.ballistic_scaling,
            min_position_scale=self.config.min_position_scale,
            max_position_scale=self.config.max_position_scale,
        )

    def preview(self, touch_pose: PoseSE3, *, source_ts: float | None = None) -> PoseSE3:
        """Pure read-only coupled 6D target computation (does NOT mutate mapper state)."""
        if not self.is_anchored:
            raise RuntimeError("RelativePose6DMapper neutral has not been established")
        self._check_touch_frame(touch_pose)
        assert self._last_target is not None
        if not self._clutch_engaged:
            return self._last_target

        assert self._p_touch_anchor is not None and self._r_touch_anchor is not None
        assert self._p_robot_anchor is not None and self._r_robot_anchor is not None

        p_touch = touch_pose.position_vec
        r_touch = touch_pose.rotation_matrix

        if self.config.ballistic_scaling:
            assert self._last_touch is not None
            dp_touch = p_touch - self._last_touch.position_vec
            dp_ur_step = self._r_align @ dp_touch
            if self.config.ballistic_z_linear_scale is not None:
                eff_scale, _ = self._ballistic_step(dp_ur_step[:2], source_ts)
                p_xy = self._last_target.position_vec[:2] + eff_scale * dp_ur_step[:2]
                dp_ur_anchor = self._r_align @ (p_touch - self._p_touch_anchor)
                p_z = float(self._p_robot_anchor[2] + float(self.config.ballistic_z_linear_scale) * dp_ur_anchor[2])
                p_target = np.array([float(p_xy[0]), float(p_xy[1]), p_z], dtype=np.float64)
            else:
                eff_scale, _ = self._ballistic_step(dp_touch, source_ts)
                p_target = self._last_target.position_vec + eff_scale * dp_ur_step
        else:
            p_target = self._p_robot_anchor + self.config.position_scale * (
                self._r_align @ (p_touch - self._p_touch_anchor)
            )
        if self._orientation_locked:
            assert self._locked_rot is not None
            r_target = self._locked_rot
        else:
            r_delta_touch = r_touch @ self._r_touch_anchor.T
            r_target = self._r_rot_align @ r_delta_touch @ self._r_rot_align.T @ self._r_robot_anchor

        return PoseSE3.from_position_rot(
            p_target,
            r_target,
            frame_id=self.config.ur_tcp_frame_id,
            reference_xyzw=self._last_target.quaternion_xyzw,
        )

    def record_clutched_touch(self, touch_pose: PoseSE3, *, source_ts: float | None = None) -> PoseSE3:
        """Record latest Touch pose while clutched without changing held target pose."""
        if not self.is_anchored or self._last_target is None:
            raise RuntimeError("RelativePose6DMapper neutral has not been established")
        self._check_touch_frame(touch_pose)
        self._last_touch = touch_pose
        if source_ts is not None:
            self._last_touch_ts = float(source_ts)
        self._smoothed_speed_m_s = 0.0
        self._last_effective_scale = self._default_scale()
        return self._last_target

    def commit_update(
        self,
        touch_pose: PoseSE3,
        target_pose: PoseSE3,
        *,
        source_ts: float | None = None,
    ) -> None:
        """Commit a verified target pose only after downstream IK convergence succeeds."""
        if not self.is_anchored:
            raise RuntimeError("RelativePose6DMapper neutral has not been established")
        self._check_touch_frame(touch_pose)
        self._check_robot_frame(target_pose)
        if self.config.ballistic_scaling and self._last_touch is not None:
            dp_touch = touch_pose.position_vec - self._last_touch.position_vec
            speed_vec = (self._r_align @ dp_touch)[:2] if self.config.ballistic_z_linear_scale is not None else dp_touch
            eff_scale, v_smooth = self._ballistic_step(speed_vec, source_ts)
            self._last_effective_scale = eff_scale
            self._smoothed_speed_m_s = v_smooth
        else:
            self._last_effective_scale = float(self.config.position_scale)
        if source_ts is not None:
            self._last_touch_ts = float(source_ts)
        self._last_touch = touch_pose
        self._last_target = target_pose

    def update(self, touch_pose: PoseSE3, *, source_ts: float | None = None) -> PoseSE3:
        """Compute and immediately commit coupled 6D target pose in UR base frame."""
        target = self.preview(touch_pose, source_ts=source_ts)
        if not self._clutch_engaged:
            return self.record_clutched_touch(touch_pose, source_ts=source_ts)
        self.commit_update(touch_pose, target, source_ts=source_ts)
        return target

    def set_orientation_lock(
        self,
        locked: bool,
        current_touch: PoseSE3 | None = None,
    ) -> PoseSE3:
        """Toggle independent orientation lock without introducing any orientation jump."""
        if not self.is_anchored or self._last_target is None:
            raise RuntimeError("Cannot toggle orientation lock before neutral is established")
        locked = bool(locked)
        if current_touch is not None:
            self._check_touch_frame(current_touch)
            self._last_touch = current_touch

        if locked and not self._orientation_locked:
            self._locked_rot = self._last_target.rotation_matrix
            self._orientation_locked = True
        elif not locked and self._orientation_locked:
            assert self._last_touch is not None
            # Re-anchor orientation to current Touch & locked robot orientation -> zero jump.
            self._r_touch_anchor = self._last_touch.rotation_matrix
            self._r_robot_anchor = self._last_target.rotation_matrix
            self._locked_rot = None
            self._orientation_locked = False
        return self._last_target

    def disengage_clutch(self) -> PoseSE3:
        """Pause relative pose tracking while holding target pose steady (reposition Touch)."""
        if not self.is_anchored or self._last_target is None:
            raise RuntimeError("Cannot disengage clutch before neutral is established")
        self._clutch_engaged = False
        return self._last_target

    def engage_clutch(
        self,
        touch_pose: PoseSE3,
        robot_pose: PoseSE3 | None = None,
        *,
        source_ts: float | None = None,
    ) -> PoseSE3:
        """Re-engage clutch and re-anchor at current Touch & robot/held pose with zero jump."""
        return self.reanchor(touch_pose=touch_pose, robot_pose=robot_pose, source_ts=source_ts)

    def reanchor(
        self,
        touch_pose: PoseSE3,
        robot_pose: PoseSE3 | None = None,
        *,
        source_ts: float | None = None,
    ) -> PoseSE3:
        """Re-anchor Touch and robot references seamlessly without jump."""
        if not self.is_anchored or self._last_target is None:
            raise RuntimeError("Cannot reanchor before neutral is established")
        self._check_touch_frame(touch_pose)
        anchor_robot = self._last_target if robot_pose is None else robot_pose
        self._check_robot_frame(anchor_robot)

        self._p_touch_anchor = touch_pose.position_vec
        self._r_touch_anchor = touch_pose.rotation_matrix
        self._p_robot_anchor = anchor_robot.position_vec
        self._r_robot_anchor = anchor_robot.rotation_matrix
        if self._orientation_locked and (robot_pose is not None or self._locked_rot is None):
            self._locked_rot = anchor_robot.rotation_matrix
        self._last_touch = touch_pose
        self._last_target = anchor_robot
        if source_ts is not None:
            self._last_touch_ts = float(source_ts)
        self._smoothed_speed_m_s = 0.0
        self._last_effective_scale = self._default_scale()
        self._clutch_engaged = True
        return anchor_robot


def map_touch_joints(positions: Sequence[float], names: Sequence[str] = ()) -> tuple[float, ...]:
    """Preserved Touch -> UR3 nominal joint sign/order mapping (pure math, no ROS/hardware)."""
    if names:
        if len(names) != len(positions) or len(set(names)) != len(names):
            raise ValueError("Touch joint names must be unique and match position count")
        lookup = dict(zip(names, positions))
        if not all(name in lookup for name in TOUCH_JOINT_NAMES):
            raise ValueError(f"Expected Touch joints {TOUCH_JOINT_NAMES}")
        h = [float(lookup[name]) for name in TOUCH_JOINT_NAMES]
    else:
        if len(positions) != 6:
            raise ValueError("Expected exactly six unnamed Touch joint positions")
        h = [float(v) for v in positions]
    if not all(math.isfinite(v) for v in h):
        raise ValueError("Touch joint angles must be finite radians")
    return (
        h[0] + 1.5708,
        -h[1],
        1.5708 - h[2],
        h[4] + 0.8,
        h[3] - 4.7124,
        h[5] - 3.1416,
    )


class RelativeJointMapper:
    """Optional relative joint-space target source (unwrapped continuous deltas, no artificial clamp)."""

    def __init__(self, scale: float = 1.0) -> None:
        if not math.isfinite(scale) or not 0.0 < scale <= 1.0:
            raise ValueError("joint scale must be finite and in (0, 1]")
        self.scale = float(scale)
        self._previous_mapped: tuple[float, ...] | None = None
        self._robot_anchor: tuple[float, ...] | None = None
        self._delta: list[float] = [0.0] * 6
        self._last_target: tuple[float, ...] | None = None
        self._clutch_engaged: bool = True

    @property
    def is_anchored(self) -> bool:
        return self._last_target is not None

    @property
    def clutch_engaged(self) -> bool:
        return self._clutch_engaged

    @property
    def last_target(self) -> tuple[float, ...] | None:
        return self._last_target

    def reset(self) -> None:
        self._previous_mapped = None
        self._robot_anchor = None
        self._delta = [0.0] * 6
        self._last_target = None
        self._clutch_engaged = True

    def establish_neutral(
        self,
        touch_positions: Sequence[float],
        robot_joints: Sequence[float],
        touch_names: Sequence[str] = (),
    ) -> tuple[float, ...]:
        mapped = map_touch_joints(touch_positions, touch_names)
        robot = finite_six(robot_joints, "robot_joints")
        self._previous_mapped = mapped
        self._robot_anchor = robot
        self._delta = [0.0] * 6
        self._last_target = robot
        self._clutch_engaged = True
        return robot

    def update(
        self,
        touch_positions: Sequence[float],
        touch_names: Sequence[str] = (),
    ) -> tuple[float, ...]:
        if not self.is_anchored or self._previous_mapped is None or self._robot_anchor is None:
            raise RuntimeError("RelativeJointMapper neutral has not been established")
        mapped = map_touch_joints(touch_positions, touch_names)
        if not self._clutch_engaged:
            self._previous_mapped = mapped
            assert self._last_target is not None
            return self._last_target
        self._delta = [
            d + wrap_to_pi(q - p)
            for d, q, p in zip(self._delta, mapped, self._previous_mapped)
        ]
        self._previous_mapped = mapped
        target = tuple(r + self.scale * d for r, d in zip(self._robot_anchor, self._delta))
        self._last_target = target
        return target

    def disengage_clutch(self) -> tuple[float, ...]:
        if not self.is_anchored or self._last_target is None:
            raise RuntimeError("Cannot disengage clutch before neutral is established")
        self._clutch_engaged = False
        return self._last_target

    def reanchor(
        self,
        touch_positions: Sequence[float],
        robot_joints: Sequence[float] | None = None,
        touch_names: Sequence[str] = (),
    ) -> tuple[float, ...]:
        if not self.is_anchored or self._last_target is None:
            raise RuntimeError("Cannot reanchor before neutral is established")
        anchor_robot = self._last_target if robot_joints is None else finite_six(robot_joints, "robot_joints")
        return self.establish_neutral(touch_positions, anchor_robot, touch_names)


@dataclass(frozen=True)
class TouchAlignmentEstimate:
    """Result of pure offline/read-only 3-axis Touch translation + rotation alignment estimation."""

    r_align: tuple[tuple[float, float, float], ...]
    touch_rot_basis: tuple[tuple[float, float, float], ...]
    r_rot_align: tuple[tuple[float, float, float], ...]
    max_pos_axis_error_deg: float
    max_rot_axis_error_deg: float
    deviation_from_omni_state_basis_deg: float

    def to_dict(self) -> dict[str, object]:
        return {
            "r_align": [list(row) for row in self.r_align],
            "touch_rot_basis": [list(row) for row in self.touch_rot_basis],
            "r_rot_align": [list(row) for row in self.r_rot_align],
            "max_pos_axis_error_deg": self.max_pos_axis_error_deg,
            "max_rot_axis_error_deg": self.max_rot_axis_error_deg,
            "deviation_from_omni_state_basis_deg": self.deviation_from_omni_state_basis_deg,
        }


def _kabsch_fit_axes(
    src_vecs: Sequence[Sequence[float]],
    dst_vecs: Sequence[Sequence[float]],
    *,
    min_norm: float,
    min_sv: float = 0.15,
    label: str,
) -> tuple[np.ndarray, float]:
    """Fit proper SO(3) rotation R minimizing sum ||R @ u_i - v_i||^2 on unit directions."""
    if len(src_vecs) < 3 or len(src_vecs) != len(dst_vecs):
        raise ValueError(f"{label}: expected >= 3 paired 3D vectors of equal length")
    u_rows: list[np.ndarray] = []
    v_rows: list[np.ndarray] = []
    for idx, (s, d) in enumerate(zip(src_vecs, dst_vecs)):
        sa = np.asarray(s, dtype=np.float64).reshape(-1)
        da = np.asarray(d, dtype=np.float64).reshape(-1)
        if sa.shape != (3,) or da.shape != (3,) or not (np.all(np.isfinite(sa)) and np.all(np.isfinite(da))):
            raise ValueError(f"{label}[{idx}]: vectors must be finite 3D arrays")
        sn = float(np.linalg.norm(sa))
        dn = float(np.linalg.norm(da))
        if sn < min_norm:
            raise ValueError(f"{label}[{idx}]: source sample magnitude {sn:.6g} below threshold {min_norm}")
        if dn < 1e-6:
            raise ValueError(f"{label}[{idx}]: target axis direction must be non-zero")
        u_rows.append(sa / sn)
        v_rows.append(da / dn)
    u_mat = np.vstack(u_rows)
    v_mat = np.vstack(v_rows)
    sv_u = np.linalg.svd(u_mat, compute_uv=False)
    sv_v = np.linalg.svd(v_mat, compute_uv=False)
    if float(sv_u[-1]) < min_sv or float(sv_v[-1]) < min_sv:
        raise ValueError(
            f"{label}: probe directions are ill-conditioned/coplanar "
            f"(min singular values src={sv_u[-1]:.4f}, dst={sv_v[-1]:.4f} < {min_sv})"
        )
    cov = v_mat.T @ u_mat
    p_mat, _, qt_mat = np.linalg.svd(cov)
    det_sign = 1.0 if float(np.linalg.det(p_mat @ qt_mat)) >= 0.0 else -1.0
    r_mat = p_mat @ np.diag([1.0, 1.0, det_sign]) @ qt_mat
    r_mat = validate_rotation_matrix(r_mat)

    max_err_deg = 0.0
    for u, v in zip(u_rows, v_rows):
        ru = r_mat @ u
        err_deg = math.degrees(math.atan2(float(np.linalg.norm(np.cross(ru, v))), float(np.dot(ru, v))))
        if err_deg > max_err_deg:
            max_err_deg = err_deg
    return r_mat, max_err_deg


def estimate_touch_alignment_from_axes(
    pos_deltas_touch: Sequence[Sequence[float]],
    pos_dirs_ur: Sequence[Sequence[float]],
    rot_deltas_touch: Sequence[np.ndarray],
    rot_axes_ur: Sequence[Sequence[float]],
    *,
    min_translation_m: float = 1e-3,
    min_rotation_rad: float = 0.05,
) -> TouchAlignmentEstimate:
    """Estimate Touch->UR `r_align` and driver `touch_rot_basis` from read-only 3-axis probes.

    Pure math (no ROS/hardware). Pass observed Touch `/map` position displacements
    `p_i - p_0` along known UR `base` directions and observed raw relative rotations
    `R_pub_i @ R_pub_0.T` about known UR `base` axes.
    """
    r_align_np, max_pos_err = _kabsch_fit_axes(
        pos_deltas_touch,
        pos_dirs_ur,
        min_norm=min_translation_m,
        label="translation_probes",
    )
    rotvecs_touch: list[np.ndarray] = []
    for idx, r_delta in enumerate(rot_deltas_touch):
        r_valid = validate_rotation_matrix(r_delta)
        rv = rot_to_rotvec(r_valid)
        if float(np.linalg.norm(rv)) < min_rotation_rad:
            raise ValueError(
                f"rotation_probes[{idx}]: rotation angle {float(np.linalg.norm(rv)):.4f} rad "
                f"below threshold {min_rotation_rad} rad"
            )
        rotvecs_touch.append(rv)
    r_rot_align_np, max_rot_err = _kabsch_fit_axes(
        rotvecs_touch,
        rot_axes_ur,
        min_norm=min_rotation_rad,
        label="rotation_probes",
    )
    touch_rot_basis_np = validate_rotation_matrix(r_align_np.T @ r_rot_align_np)
    omni_ref = np.asarray(OMNI_STATE_ROT_TO_MAP_BASIS, dtype=np.float64)
    dev_omni_deg = math.degrees(rotation_error_rad(touch_rot_basis_np, omni_ref))

    def _as_tuple3x3(m: np.ndarray) -> tuple[tuple[float, float, float], ...]:
        return tuple(tuple(float(v) for v in row) for row in m)

    return TouchAlignmentEstimate(
        r_align=_as_tuple3x3(r_align_np),
        touch_rot_basis=_as_tuple3x3(touch_rot_basis_np),
        r_rot_align=_as_tuple3x3(r_rot_align_np),
        max_pos_axis_error_deg=max_pos_err,
        max_rot_axis_error_deg=max_rot_err,
        deviation_from_omni_state_basis_deg=dev_omni_deg,
    )
