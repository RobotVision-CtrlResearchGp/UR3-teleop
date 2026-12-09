"""Tests for UR3 nominal URDF kinematics, frame conventions, Jacobian, and coupled 6D IK."""

from __future__ import annotations

import json
import math
import unittest

import numpy as np

from teleop_v2.config import (
    DEFAULT_NOMINAL_URDF,
    DEFAULT_URDF_PROVENANCE,
    NOMINAL_DEMO_JOINTS_RAD,
    TcpOffset,
)
from teleop_v2.kinematics import IKStatus, UR3Kinematics
from teleop_v2.transforms import (
    PoseSE3,
    axis_angle_to_rot,
    rot_to_rotvec,
    rotation_error_rad,
    rpy_to_rot,
)


class TestUR3KinematicsAndIK(unittest.TestCase):
    def setUp(self) -> None:
        self.kin_base = UR3Kinematics(urdf_path=DEFAULT_NOMINAL_URDF, base_frame="base", tip_frame="tool0")
        self.kin_base_link = UR3Kinematics(
            urdf_path=DEFAULT_NOMINAL_URDF, base_frame="base_link", tip_frame="tool0"
        )

    def test_urdf_provenance_is_explicitly_nominal(self) -> None:
        self.assertTrue(DEFAULT_NOMINAL_URDF.is_file())
        prov = json.loads(DEFAULT_URDF_PROVENANCE.read_text(encoding="utf-8"))
        self.assertFalse(prov["calibrated"])
        self.assertEqual(prov["source_path"], ".runtime/sim/ur3.urdf")

    def test_base_vs_base_link_pi_around_z_difference(self) -> None:
        q = NOMINAL_DEMO_JOINTS_RAD
        t_base = self.kin_base.fk_matrix(q)
        t_base_link = self.kin_base_link.fk_matrix(q)
        rz_pi = np.diag([-1.0, -1.0, 1.0, 1.0])
        self.assertTrue(np.allclose(t_base_link, rz_pi @ t_base, atol=1e-12))

    def test_explicit_tcp_offset_changes_fk_and_ik(self) -> None:
        tcp = TcpOffset(xyz=(0.01, -0.02, 0.145), rpy=(0.1, -0.05, 0.2), calibrated=False, source="test_tcp")
        kin_tcp = UR3Kinematics(urdf_path=DEFAULT_NOMINAL_URDF, base_frame="base", tip_frame="tool0", tcp_offset=tcp)
        q = NOMINAL_DEMO_JOINTS_RAD
        t_tool0 = self.kin_base.fk_matrix(q, include_tcp=False)
        t_tcp = kin_tcp.fk_matrix(q, include_tcp=True)
        # TCP position must differ by exact offset norm in world space.
        dist = float(np.linalg.norm(t_tcp[:3, 3] - t_tool0[:3, 3]))
        self.assertAlmostEqual(dist, float(np.linalg.norm(tcp.xyz)), places=10)

        # Solve coupled 6D IK with TCP offset active.
        q_target = tuple(a + b for a, b in zip(q, (0.08, -0.06, 0.05, 0.07, -0.05, 0.12)))
        target_pose = kin_tcp.fk(q_target, include_tcp=True)
        res = kin_tcp.solve_ik(target_pose, q_seed=q, include_tcp=True)
        self.assertTrue(res.converged, res.reason)
        self.assertEqual(res.status, IKStatus.OK)
        self.assertIsNotNone(res.q)
        pos_err, rot_err = kin_tcp.pose_residual(res.q, target_pose, include_tcp=True)  # type: ignore[arg-type]
        self.assertLess(pos_err, 1e-4)
        self.assertLess(rot_err, 1e-3)

    def test_analytical_jacobian_matches_finite_differences(self) -> None:
        tcp = TcpOffset(xyz=(0.0, 0.0, 0.12), rpy=(0.0, 0.0, 0.3), calibrated=False, source="test_jac")
        kin = UR3Kinematics(tcp_offset=tcp)
        q = np.array(NOMINAL_DEMO_JOINTS_RAD, dtype=np.float64)
        t0, jac_ana = kin.fk_and_jacobian(q, include_tcp=True)
        eps = 1e-7
        jac_num = np.zeros((6, 6), dtype=np.float64)
        for i in range(6):
            dq = np.zeros(6, dtype=np.float64)
            dq[i] = eps
            tp = kin.fk_matrix(q + dq, include_tcp=True)
            tm = kin.fk_matrix(q - dq, include_tcp=True)
            jac_num[:3, i] = (tp[:3, 3] - tm[:3, 3]) / (2.0 * eps)
            jac_num[3:, i] = rot_to_rotvec(tp[:3, :3] @ tm[:3, :3].T) / (2.0 * eps)
        self.assertTrue(np.allclose(jac_ana, jac_num, atol=1e-6))

    def test_coupled_6d_translation_and_rotation_ik(self) -> None:
        q_seed = NOMINAL_DEMO_JOINTS_RAD
        p0 = self.kin_base.fk(q_seed)
        # Simultaneous 4 cm translation + 25 deg oblique rotation.
        r_delta = axis_angle_to_rot((0.6, -0.5, 0.62), math.radians(25.0))
        target = PoseSE3.from_position_rot(
            p0.position_vec + np.array([0.025, -0.020, 0.025]),
            r_delta @ p0.rotation_matrix,
            frame_id="base",
        )
        res = self.kin_base.solve_ik(target, q_seed=q_seed)
        self.assertTrue(res.converged, res.reason)
        self.assertEqual(res.status, IKStatus.OK)
        assert res.q is not None
        self.assertLess(res.pos_error_m, 1e-4)
        self.assertLess(res.rot_error_rad, 1e-3)
        pos_err, rot_err = self.kin_base.pose_residual(res.q, target)
        self.assertLess(pos_err, 1e-4)
        self.assertLess(rot_err, 1e-3)

    def test_continuous_wrist3_crosses_2pi_without_jump(self) -> None:
        # Start near -2*pi (-362.5 deg = -6.327 rad) and spin continuously past -2*pi and beyond +2*pi.
        q_cur = list(NOMINAL_DEMO_JOINTS_RAD)
        # Spin tool around its Z axis continuously for 450 degrees in 15-deg increments.
        self.assertTrue(self.kin_base.continuous_mask[5])
        prev_q6 = q_cur[5]
        for step in range(30):
            p_cur = self.kin_base.fk(q_cur)
            # Rotate around local tool Z axis by +15 deg (mostly drives wrist_3_joint).
            r_next = p_cur.rotation_matrix @ axis_angle_to_rot((0.0, 0.0, 1.0), math.radians(15.0))
            target = PoseSE3.from_position_rot(p_cur.position_vec, r_next, frame_id="base")
            res = self.kin_base.solve_ik(target, q_seed=q_cur, max_joint_jump_rad=0.5)
            self.assertTrue(res.converged, f"Failed at step {step}: {res.reason}")
            assert res.q is not None
            # Must NEVER exhibit a 2*pi jump!
            self.assertLess(abs(res.q[5] - prev_q6), 0.35)
            prev_q6 = res.q[5]
            q_cur = list(res.q)
        # Confirm wrist_3 actually crossed the -2*pi boundary cleanly by > 6 rad total.
        self.assertGreater(abs(q_cur[5] - NOMINAL_DEMO_JOINTS_RAD[5]), 6.5)

    def test_unreachable_singular_joint_limit_and_invalid_rejected(self) -> None:
        q_seed = NOMINAL_DEMO_JOINTS_RAD
        # 1) Far unreachable target (2 m away).
        far = PoseSE3.from_position_rot((2.0, 0.0, 0.5), np.eye(3), frame_id="base")
        res_far = self.kin_base.solve_ik(far, q_seed=q_seed)
        self.assertFalse(res_far.converged)
        self.assertEqual(res_far.status, IKStatus.UNREACHABLE)
        self.assertIsNone(res_far.q)

        # 2) Wrong frame_id -> INVALID_INPUT.
        bad_frame = PoseSE3.from_position_rot((0.1, -0.2, 0.3), np.eye(3), frame_id="/map")
        res_bad = self.kin_base.solve_ik(bad_frame, q_seed=q_seed)
        self.assertFalse(res_bad.converged)
        self.assertEqual(res_bad.status, IKStatus.INVALID_INPUT)
        self.assertIsNone(res_bad.q)

        # 3) Singular configuration (fully extended arm q=[0,0,0,0,0,0] has rank-deficient Jacobian).
        q_sing = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        pose_sing = self.kin_base.fk(q_sing)
        res_sing = self.kin_base.solve_ik(pose_sing, q_seed=q_sing, min_sigma=1e-2)
        self.assertFalse(res_sing.converged)
        self.assertEqual(res_sing.status, IKStatus.SINGULAR)
        self.assertIsNone(res_sing.q)

        # 4) Seed outside revolute joint limits (elbow_joint limit is [-pi, pi]).
        bad_seed = (0.0, -1.5, 3.5, -1.0, -1.5, 0.0)
        res_lim = self.kin_base.solve_ik(self.kin_base.fk(q_seed), q_seed=bad_seed)
        self.assertFalse(res_lim.converged)
        self.assertEqual(res_lim.status, IKStatus.JOINT_LIMIT)
        self.assertIsNone(res_lim.q)

    def test_iterative_near_boundary_unreachable_joint_limit_and_jump_rejection(self) -> None:
        q_seed = NOMINAL_DEMO_JOINTS_RAD
        # 1) Near-boundary unreachable (passes 0.652m sphere pre-check, must iterate and refuse without dropping dims).
        p0 = self.kin_base.fk(q_seed)
        # Shoulder is at (0, 0, 0.1519); place target at distance ~0.60m from shoulder with awkward orientation.
        near_far = PoseSE3.from_position_rot((0.45, -0.38, 0.25), p0.rotation_matrix, frame_id="base")
        res_nf = self.kin_base.solve_ik(near_far, q_seed=q_seed, max_iters=40)
        self.assertFalse(res_nf.converged)
        self.assertGreater(res_nf.iterations, 0)
        self.assertIn(res_nf.status, (IKStatus.UNREACHABLE, IKStatus.SINGULAR, IKStatus.NON_CONVERGENT))
        self.assertIsNone(res_nf.q)

        # 2) Valid seed near elbow_joint upper limit (+pi); target pushes elbow past +pi -> iterative JOINT_LIMIT.
        q_near_lim = (0.5, -1.2, math.pi - 0.03, -1.0, -1.5, 0.0)
        q_beyond = (0.5, -1.2, math.pi + 0.15, -1.0, -1.5, 0.0)
        target_beyond = self.kin_base.fk(q_beyond)
        res_iter_lim = self.kin_base.solve_ik(target_beyond, q_seed=q_near_lim, max_iters=30)
        self.assertFalse(res_iter_lim.converged)
        self.assertGreater(res_iter_lim.iterations, 0)
        self.assertEqual(res_iter_lim.status, IKStatus.JOINT_LIMIT)
        self.assertIsNone(res_iter_lim.q)

        # 3) max_joint_jump_rad rejects large converged branch jump cleanly.
        target_far_angle = PoseSE3.from_position_rot(
            p0.position_vec,
            axis_angle_to_rot((0.0, 0.0, 1.0), 0.6) @ p0.rotation_matrix,
            frame_id="base",
        )
        res_jump = self.kin_base.solve_ik(target_far_angle, q_seed=q_seed, max_joint_jump_rad=0.05)
        self.assertFalse(res_jump.converged)
        self.assertEqual(res_jump.status, IKStatus.NON_CONVERGENT)
        self.assertIsNone(res_jump.q)

    def test_urdf_parser_rejects_zero_axis_and_invalid_limits(self) -> None:
        from pathlib import Path
        import tempfile

        base_xml = DEFAULT_NOMINAL_URDF.read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as tmp:
            bad_axis = Path(tmp) / "zero_axis.urdf"
            self.assertIn('<axis xyz="0 0 1"/>', base_xml)
            bad_axis.write_text(base_xml.replace('<axis xyz="0 0 1"/>', '<axis xyz="0 0 0"/>', 1), encoding="utf-8")
            with self.assertRaises(ValueError):
                UR3Kinematics(urdf_path=bad_axis)

            bad_lim = Path(tmp) / "inverted_limit.urdf"
            self.assertIn('lower="-6.283185307179586" upper="6.283185307179586"', base_xml)
            bad_lim.write_text(
                base_xml.replace('lower="-6.283185307179586" upper="6.283185307179586"', 'lower="2.0" upper="-2.0"', 1),
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                UR3Kinematics(urdf_path=bad_lim)


if __name__ == "__main__":
    unittest.main()
