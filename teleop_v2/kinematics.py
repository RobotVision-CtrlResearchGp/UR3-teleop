"""Nominal UR3 URDF chain parser, analytical Jacobian, and bounded coupled 6D IK."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
import math
from pathlib import Path
from typing import Sequence
import xml.etree.ElementTree as ET

import numpy as np

from .config import DEFAULT_NOMINAL_URDF, TcpOffset, UR_JOINT_NAMES
from .transforms import (
    PoseSE3,
    axis_angle_to_rot,
    finite_six,
    invert_transform,
    make_transform,
    normalize_frame_id,
    rot_to_rotvec,
    rotation_error_rad,
    rpy_to_rot,
    wrap_to_pi,
)


class IKStatus(str, Enum):
    OK = "ok"
    INVALID_INPUT = "invalid_input"
    UNREACHABLE = "unreachable"
    SINGULAR = "singular"
    JOINT_LIMIT = "joint_limit"
    NON_CONVERGENT = "non_convergent"


@dataclass(frozen=True)
class JointSpec:
    name: str
    joint_type: str  # "fixed", "revolute", "continuous"
    parent: str
    child: str
    origin_xyz: tuple[float, float, float]
    origin_rpy: tuple[float, float, float]
    axis: tuple[float, float, float]
    lower: float | None
    upper: float | None
    velocity_limit: float | None

    @property
    def origin_transform(self) -> np.ndarray:
        return make_transform(rpy_to_rot(*self.origin_rpy), self.origin_xyz)


@dataclass(frozen=True)
class _ChainSegment:
    joint: JointSpec
    reversed_edge: bool
    active_index: int | None  # 0..5 for actuated joints, None for fixed


@dataclass(frozen=True)
class IKResult:
    converged: bool
    status: IKStatus
    q: tuple[float, ...] | None
    pos_error_m: float
    rot_error_rad: float
    iterations: int
    min_singular_value: float
    reason: str = ""


def _parse_floats(text: str | None, default: tuple[float, float, float]) -> tuple[float, float, float]:
    if not text:
        return default
    parts = [float(p) for p in text.strip().split()]
    if len(parts) != 3 or not all(math.isfinite(v) for v in parts):
        raise ValueError(f"Expected 3 finite floats in URDF attribute, got {text!r}")
    return (parts[0], parts[1], parts[2])


def parse_urdf_joints(urdf_path: Path) -> dict[str, JointSpec]:
    """Parse all joints from a flattened URDF XML file."""
    tree = ET.parse(str(urdf_path))
    root = tree.getroot()
    joints: dict[str, JointSpec] = {}
    for elem in root.findall("joint"):
        name = elem.attrib["name"]
        jtype = elem.attrib["type"]
        parent = elem.find("parent").attrib["link"]  # type: ignore[union-attr]
        child = elem.find("child").attrib["link"]  # type: ignore[union-attr]
        origin = elem.find("origin")
        xyz = _parse_floats(origin.attrib.get("xyz") if origin is not None else None, (0.0, 0.0, 0.0))
        rpy = _parse_floats(origin.attrib.get("rpy") if origin is not None else None, (0.0, 0.0, 0.0))
        axis_elem = elem.find("axis")
        axis = _parse_floats(axis_elem.attrib.get("xyz") if axis_elem is not None else None, (0.0, 0.0, 1.0))
        if jtype in ("revolute", "continuous") and math.sqrt(sum(v * v for v in axis)) < 1e-9:
            raise ValueError(f"Actuated URDF joint {name!r} has zero axis vector")
        limit_elem = elem.find("limit")
        lower = float(limit_elem.attrib["lower"]) if (limit_elem is not None and "lower" in limit_elem.attrib) else None
        upper = float(limit_elem.attrib["upper"]) if (limit_elem is not None and "upper" in limit_elem.attrib) else None
        vel = float(limit_elem.attrib["velocity"]) if (limit_elem is not None and "velocity" in limit_elem.attrib) else None
        if lower is not None and not math.isfinite(lower):
            raise ValueError(f"URDF joint {name!r} has non-finite lower limit: {lower}")
        if upper is not None and not math.isfinite(upper):
            raise ValueError(f"URDF joint {name!r} has non-finite upper limit: {upper}")
        if lower is not None and upper is not None and lower > upper:
            raise ValueError(f"URDF joint {name!r} has lower ({lower}) > upper ({upper})")
        if vel is not None and (not math.isfinite(vel) or vel <= 0.0):
            raise ValueError(f"URDF joint {name!r} has invalid velocity limit: {vel}")
        joints[name] = JointSpec(
            name=name,
            joint_type=jtype,
            parent=parent,
            child=child,
            origin_xyz=xyz,
            origin_rpy=rpy,
            axis=axis,
            lower=lower,
            upper=upper,
            velocity_limit=vel,
        )
    return joints


class UR3Kinematics:
    """UR3 serial-chain FK, analytical geometric Jacobian, and coupled 6D IK.

    Parses the URDF kinematic tree generically from `base_frame` (default UR controller
    'base') to 'tool0', automatically handling the pi-around-Z transform between
    ROS REP-103 'base_link' and UR controller 'base'.
    """

    def __init__(
        self,
        urdf_path: Path | str = DEFAULT_NOMINAL_URDF,
        base_frame: str = "base",
        tip_frame: str = "tool0",
        tcp_offset: TcpOffset | None = None,
    ) -> None:
        self.urdf_path = Path(urdf_path)
        self.base_frame = normalize_frame_id(base_frame)
        self.tip_frame = normalize_frame_id(tip_frame)
        self.tcp_offset = tcp_offset or TcpOffset()
        self.tcp_offset.validate()
        self._tcp_transform = make_transform(rpy_to_rot(*self.tcp_offset.rpy), self.tcp_offset.xyz)
        self._tcp_transform_inv = invert_transform(self._tcp_transform)

        all_joints = parse_urdf_joints(self.urdf_path)
        self._segments = self._build_chain(all_joints, self.base_frame, self.tip_frame)
        self.active_joints: tuple[JointSpec, ...] = tuple(
            seg.joint for seg in self._segments if seg.active_index is not None
        )
        if tuple(j.name for j in self.active_joints) != UR_JOINT_NAMES:
            raise ValueError(
                f"Expected UR3 joint chain {UR_JOINT_NAMES}, parsed {tuple(j.name for j in self.active_joints)}"
            )
        self._base_to_shoulder_xyz = self._compute_shoulder_origin()
        self._max_tool0_reach_m = self._compute_max_tool0_reach()

    @staticmethod
    def _build_chain(
        joints: dict[str, JointSpec],
        start_link: str,
        end_link: str,
    ) -> tuple[_ChainSegment, ...]:
        adj: dict[str, list[tuple[str, JointSpec, bool]]] = {}
        for joint in joints.values():
            adj.setdefault(joint.parent, []).append((joint.child, joint, False))
            adj.setdefault(joint.child, []).append((joint.parent, joint, True))

        if start_link not in adj or end_link not in adj:
            raise ValueError(f"Links {start_link!r} or {end_link!r} not found in URDF")

        visited = {start_link}
        queue: deque[tuple[str, list[tuple[JointSpec, bool]]]] = deque([(start_link, [])])
        path: list[tuple[JointSpec, bool]] | None = None
        while queue:
            link, edges = queue.popleft()
            if link == end_link:
                path = edges
                break
            for nxt, joint, rev in adj.get(link, ()):
                if nxt not in visited:
                    visited.add(nxt)
                    queue.append((nxt, edges + [(joint, rev)]))
        if path is None:
            raise ValueError(f"No kinematic path from {start_link!r} to {end_link!r} in URDF")

        segments: list[_ChainSegment] = []
        active_idx = 0
        for joint, rev in path:
            if joint.joint_type == "fixed":
                segments.append(_ChainSegment(joint=joint, reversed_edge=rev, active_index=None))
            elif joint.joint_type in ("revolute", "continuous"):
                if rev:
                    raise ValueError(f"Actuated joint {joint.name!r} traversed in reverse")
                segments.append(_ChainSegment(joint=joint, reversed_edge=False, active_index=active_idx))
                active_idx += 1
            else:
                raise ValueError(f"Unsupported joint type {joint.joint_type!r} on {joint.name!r}")
        return tuple(segments)

    def _compute_shoulder_origin(self) -> np.ndarray:
        t = np.eye(4, dtype=np.float64)
        for seg in self._segments:
            t_orig = seg.joint.origin_transform
            t = t @ (invert_transform(t_orig) if seg.reversed_edge else t_orig)
            if seg.active_index == 0:
                return t[:3, 3].copy()
        return np.zeros(3, dtype=np.float64)

    def _compute_max_tool0_reach(self) -> float:
        # Strict geometric upper bound on distance from shoulder origin to tool0.
        total = 0.0
        seen_shoulder = False
        for seg in self._segments:
            if seg.active_index == 0:
                seen_shoulder = True
                continue
            if seen_shoulder:
                total += float(np.linalg.norm(seg.joint.origin_xyz))
        return total

    @property
    def joint_limits(self) -> tuple[tuple[float | None, float | None], ...]:
        """Return (lower, upper) per joint from URDF; continuous joints have (None, None)."""
        return tuple((j.lower, j.upper) for j in self.active_joints)

    @property
    def continuous_mask(self) -> tuple[bool, ...]:
        return tuple(j.joint_type == "continuous" for j in self.active_joints)

    def _clip_revolute(self, q: np.ndarray) -> tuple[np.ndarray, bool]:
        out = q.copy()
        clipped = False
        for i, joint in enumerate(self.active_joints):
            if joint.joint_type == "continuous":
                continue
            if joint.lower is not None and out[i] < joint.lower:
                out[i] = joint.lower
                clipped = True
            if joint.upper is not None and out[i] > joint.upper:
                out[i] = joint.upper
                clipped = True
        return out, clipped

    def within_limits(self, q: Sequence[float], tol: float = 1e-6) -> bool:
        vals = finite_six(q)
        for v, joint in zip(vals, self.active_joints):
            if joint.joint_type == "continuous":
                continue
            if joint.lower is not None and v < joint.lower - tol:
                return False
            if joint.upper is not None and v > joint.upper + tol:
                return False
        return True

    def fk_and_jacobian(
        self,
        q: Sequence[float],
        include_tcp: bool = True,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Compute 4x4 SE(3) FK matrix and 6x6 analytical geometric Jacobian in base_frame."""
        angles = finite_six(q)
        t = np.eye(4, dtype=np.float64)
        origins: list[np.ndarray] = []
        axes: list[np.ndarray] = []

        for seg in self._segments:
            t_orig = seg.joint.origin_transform
            if seg.reversed_edge:
                t = t @ invert_transform(t_orig)
            else:
                t = t @ t_orig
            if seg.active_index is not None:
                o_i = t[:3, 3].copy()
                z_i = t[:3, :3] @ np.asarray(seg.joint.axis, dtype=np.float64)
                z_i /= np.linalg.norm(z_i)
                origins.append(o_i)
                axes.append(z_i)
                rot_q = np.eye(4, dtype=np.float64)
                rot_q[:3, :3] = axis_angle_to_rot(seg.joint.axis, angles[seg.active_index])
                t = t @ rot_q

        if include_tcp:
            t = t @ self._tcp_transform

        p_e = t[:3, 3]
        jac = np.zeros((6, 6), dtype=np.float64)
        for i in range(6):
            jac[:3, i] = np.cross(axes[i], p_e - origins[i])
            jac[3:, i] = axes[i]
        return t, jac

    def fk_matrix(self, q: Sequence[float], include_tcp: bool = True) -> np.ndarray:
        t, _ = self.fk_and_jacobian(q, include_tcp=include_tcp)
        return t

    def fk(self, q: Sequence[float], include_tcp: bool = True) -> PoseSE3:
        t = self.fk_matrix(q, include_tcp=include_tcp)
        return PoseSE3.from_matrix(t, frame_id=self.base_frame)

    def jacobian(self, q: Sequence[float], include_tcp: bool = True) -> np.ndarray:
        _, jac = self.fk_and_jacobian(q, include_tcp=include_tcp)
        return jac

    def solve_ik(
        self,
        target_pose: PoseSE3,
        q_seed: Sequence[float],
        pos_tol_m: float = 1e-4,
        rot_tol_rad: float = 1e-3,
        max_iters: int = 60,
        min_sigma: float = 1e-3,
        max_joint_jump_rad: float | None = None,
        include_tcp: bool = True,
    ) -> IKResult:
        """Bounded coupled 6D IK (damped least squares + backtracking line search).

        - Never silently drops position or orientation dimensions to continue.
        - Preserves continuous wrist_3 continuity beyond +/-2*pi without 2*pi jump.
        - Explicitly classifies invalid, unreachable, singular, joint-limit, non-convergent.
        """
        try:
            seed = np.array(finite_six(q_seed, "q_seed"), dtype=np.float64)
            if normalize_frame_id(target_pose.frame_id) != self.base_frame:
                return IKResult(
                    converged=False,
                    status=IKStatus.INVALID_INPUT,
                    q=None,
                    pos_error_m=math.inf,
                    rot_error_rad=math.inf,
                    iterations=0,
                    min_singular_value=0.0,
                    reason=f"Target frame {target_pose.frame_id!r} != kinematics base_frame {self.base_frame!r}",
                )
            t_target = target_pose.matrix
        except ValueError as exc:
            return IKResult(
                converged=False,
                status=IKStatus.INVALID_INPUT,
                q=None,
                pos_error_m=math.inf,
                rot_error_rad=math.inf,
                iterations=0,
                min_singular_value=0.0,
                reason=str(exc),
            )

        if not self.within_limits(seed):
            return IKResult(
                converged=False,
                status=IKStatus.JOINT_LIMIT,
                q=None,
                pos_error_m=math.inf,
                rot_error_rad=math.inf,
                iterations=0,
                min_singular_value=0.0,
                reason="IK seed violates URDF revolute joint limits",
            )

        # Geometric reachability upper bound at tool0 (accounting for TCP offset).
        t_target_tool0 = t_target @ self._tcp_transform_inv if include_tcp else t_target
        shoulder_dist = float(np.linalg.norm(t_target_tool0[:3, 3] - self._base_to_shoulder_xyz))
        if shoulder_dist > self._max_tool0_reach_m + 1e-3:
            return IKResult(
                converged=False,
                status=IKStatus.UNREACHABLE,
                q=None,
                pos_error_m=shoulder_dist - self._max_tool0_reach_m,
                rot_error_rad=math.inf,
                iterations=0,
                min_singular_value=0.0,
                reason=(
                    f"Target tool0 distance from shoulder ({shoulder_dist:.4f} m) exceeds "
                    f"UR3 geometric reach ({self._max_tool0_reach_m:.4f} m)"
                ),
            )

        p_target = t_target[:3, 3]
        r_target = t_target[:3, :3]

        # Balance translation (m) and rotation (rad) at UR3 characteristic arm scale (~0.25 m).
        w_vec = np.array([1.0, 1.0, 1.0, 0.25, 0.25, 0.25], dtype=np.float64)
        q = seed.copy()
        damping = 1e-3
        pinned_at_limit = False
        min_sv = 0.0

        def eval_state(q_val: np.ndarray) -> tuple[np.ndarray, np.ndarray, float, float, float]:
            t_cur, jac = self.fk_and_jacobian(q_val, include_tcp=include_tcp)
            ep = p_target - t_cur[:3, 3]
            er = rot_to_rotvec(r_target @ t_cur[:3, :3].T)
            err = np.concatenate([ep, er])
            pos_e = float(np.linalg.norm(ep))
            rot_e = float(np.linalg.norm(er))
            cost = 0.5 * float(np.dot(w_vec * err, w_vec * err))
            return err, jac, pos_e, rot_e, cost

        err, jac, pos_e, rot_e, cost = eval_state(q)
        iters_used = 0

        for it in range(1, max_iters + 1):
            iters_used = it
            sv = np.linalg.svd(jac, compute_uv=False)
            min_sv = float(sv[-1])

            if pos_e <= pos_tol_m and rot_e <= rot_tol_rad:
                q_final = self._unwrap_continuous_near_seed(q, seed)
                if min_sv < min_sigma:
                    return IKResult(
                        converged=False,
                        status=IKStatus.SINGULAR,
                        q=None,
                        pos_error_m=pos_e,
                        rot_error_rad=rot_e,
                        iterations=it - 1,
                        min_singular_value=min_sv,
                        reason=f"Near-singular Jacobian at solution (min_sv={min_sv:.3e} < {min_sigma:.3e})",
                    )
                if max_joint_jump_rad is not None:
                    jump = float(np.max(np.abs(q_final - seed)))
                    if jump > max_joint_jump_rad:
                        return IKResult(
                            converged=False,
                            status=IKStatus.NON_CONVERGENT,
                            q=None,
                            pos_error_m=pos_e,
                            rot_error_rad=rot_e,
                            iterations=it - 1,
                            min_singular_value=min_sv,
                            reason=f"IK solution jumped {jump:.4f} rad from seed (> {max_joint_jump_rad:.4f} rad)",
                        )
                return IKResult(
                    converged=True,
                    status=IKStatus.OK,
                    q=tuple(float(v) for v in q_final),
                    pos_error_m=pos_e,
                    rot_error_rad=rot_e,
                    iterations=it - 1,
                    min_singular_value=min_sv,
                    reason="converged",
                )

            # Adaptive Levenberg-Marquardt damping near singularities.
            lam = max(damping, 0.08 * max(0.0, 1.0 - min_sv / 0.02))
            jw = jac * w_vec[:, None]
            ew = err * w_vec
            lhs = jw.T @ jw + (lam * lam) * np.eye(6)
            rhs = jw.T @ ew
            try:
                dq = np.linalg.solve(lhs, rhs)
            except np.linalg.LinAlgError:
                return IKResult(
                    converged=False,
                    status=IKStatus.SINGULAR,
                    q=None,
                    pos_error_m=pos_e,
                    rot_error_rad=rot_e,
                    iterations=it,
                    min_singular_value=min_sv,
                    reason="Linear solver failed on singular damped normal equations",
                )

            max_step = float(np.max(np.abs(dq)))
            if max_step > 0.35:
                dq = dq * (0.35 / max_step)

            accepted = False
            any_clipped = False
            min_decrease = max(1e-18, 1e-12 * cost)
            for alpha in (1.0, 0.5, 0.25, 0.1, 0.03):
                q_trial, was_clipped = self._clip_revolute(q + alpha * dq)
                any_clipped = any_clipped or was_clipped
                err_t, jac_t, pos_t, rot_t, cost_t = eval_state(q_trial)
                if cost_t < cost - min_decrease:
                    q, err, jac, pos_e, rot_e, cost = q_trial, err_t, jac_t, pos_t, rot_t, cost_t
                    pinned_at_limit = was_clipped
                    damping = max(1e-5, damping * 0.5)
                    accepted = True
                    break

            if not accepted:
                if any_clipped:
                    pinned_at_limit = True
                damping = min(2.0, damping * 4.0)
                if damping >= 2.0:
                    break

        # Final convergence check after last accepted step.
        sv = np.linalg.svd(jac, compute_uv=False)
        min_sv = float(sv[-1])
        if pos_e <= pos_tol_m and rot_e <= rot_tol_rad:
            q_final = self._unwrap_continuous_near_seed(q, seed)
            if min_sv < min_sigma:
                return IKResult(
                    converged=False,
                    status=IKStatus.SINGULAR,
                    q=None,
                    pos_error_m=pos_e,
                    rot_error_rad=rot_e,
                    iterations=iters_used,
                    min_singular_value=min_sv,
                    reason=f"Near-singular Jacobian at solution (min_sv={min_sv:.3e} < {min_sigma:.3e})",
                )
            if max_joint_jump_rad is not None:
                jump = float(np.max(np.abs(q_final - seed)))
                if jump > max_joint_jump_rad:
                    return IKResult(
                        converged=False,
                        status=IKStatus.NON_CONVERGENT,
                        q=None,
                        pos_error_m=pos_e,
                        rot_error_rad=rot_e,
                        iterations=iters_used,
                        min_singular_value=min_sv,
                        reason=f"IK solution jumped {jump:.4f} rad from seed (> {max_joint_jump_rad:.4f} rad)",
                    )
            return IKResult(
                converged=True,
                status=IKStatus.OK,
                q=tuple(float(v) for v in q_final),
                pos_error_m=pos_e,
                rot_error_rad=rot_e,
                iterations=iters_used,
                min_singular_value=min_sv,
                reason="converged",
            )

        if pinned_at_limit:
            status = IKStatus.JOINT_LIMIT
            reason = f"Blocked by URDF revolute joint limit (pos_err={pos_e:.4e} m, rot_err={rot_e:.4e} rad)"
        elif min_sv < min_sigma:
            status = IKStatus.SINGULAR
            reason = f"Near-singular configuration prevented convergence (min_sv={min_sv:.3e})"
        elif pos_e > 5e-3:
            status = IKStatus.UNREACHABLE
            reason = f"Target pose unreachable from seed (pos_err={pos_e:.4e} m, rot_err={rot_e:.4e} rad)"
        else:
            status = IKStatus.NON_CONVERGENT
            reason = f"IK did not converge within {iters_used} iterations (pos_err={pos_e:.4e} m, rot_err={rot_e:.4e} rad)"

        return IKResult(
            converged=False,
            status=status,
            q=None,
            pos_error_m=pos_e,
            rot_error_rad=rot_e,
            iterations=iters_used,
            min_singular_value=min_sv,
            reason=reason,
        )

    def _unwrap_continuous_near_seed(self, q: np.ndarray, seed: np.ndarray) -> np.ndarray:
        """Keep continuous joints (wrist_3_joint) smoothly unwrapped near seed without 2*pi jump."""
        out = q.copy()
        for i, joint in enumerate(self.active_joints):
            if joint.joint_type == "continuous":
                diff = out[i] - seed[i]
                # Only remove full 2*pi winding if solver spun by > pi; preserves smooth traversal across +/-2*pi.
                if abs(diff) > math.pi:
                    out[i] = seed[i] + wrap_to_pi(diff)
        return out

    def pose_residual(self, q: Sequence[float], target_pose: PoseSE3, include_tcp: bool = True) -> tuple[float, float]:
        """Return (position_error_m, rotation_error_rad) between FK(q) and target_pose."""
        actual = self.fk(q, include_tcp=include_tcp)
        pos_err = float(np.linalg.norm(actual.position_vec - target_pose.position_vec))
        rot_err = rotation_error_rad(target_pose.rotation_matrix, actual.rotation_matrix)
        return pos_err, rot_err
