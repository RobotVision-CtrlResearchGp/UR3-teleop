"""Tests for SO(3)/SE(3) transforms, 6D relative pose mapping, and relative joint mapping."""

from __future__ import annotations

import math
import unittest

import numpy as np

from sim.mapping import map_touch as legacy_map_touch
from teleop_v2.config import (
    IDENTITY_ROT_3X3,
    MappingConfig,
    OMNI_STATE_ROT_TO_MAP_BASIS,
    TOUCH_JOINT_NAMES,
)
from teleop_v2.mapping import (
    RelativeJointMapper,
    RelativePose6DMapper,
    estimate_touch_alignment_from_axes,
    map_touch_joints,
)
from teleop_v2.transforms import (
    PoseSE3,
    axis_angle_to_rot,
    quat_xyzw_to_rot,
    rot_to_quat_xyzw,
    rot_to_rotvec,
    rotation_error_rad,
    rotvec_to_rot,
    rpy_to_rot,
    validate_rotation_matrix,
)


class TestTransforms(unittest.TestCase):
    def test_quaternion_sign_double_cover_invariance(self) -> None:
        axis = np.array([0.3, -0.7, 0.65], dtype=np.float64)
        rot = axis_angle_to_rot(axis, 1.85)
        q_pos = rot_to_quat_xyzw(rot)
        q_neg = -q_pos
        r_pos = quat_xyzw_to_rot(q_pos)
        r_neg = quat_xyzw_to_rot(q_neg)
        self.assertTrue(np.allclose(r_pos, rot, atol=1e-12))
        self.assertTrue(np.allclose(r_neg, rot, atol=1e-12))
        self.assertTrue(np.allclose(r_pos, r_neg, atol=1e-12))

    def test_rotvec_roundtrip_zero_small_and_near_pi(self) -> None:
        axes = [
            np.array([1.0, 0.0, 0.0]),
            np.array([0.0, 1.0, 0.0]),
            np.array([0.0, 0.0, 1.0]),
            np.array([1.0, -2.0, 3.0]),
            np.array([-0.5, 0.5, -0.70710678]),
        ]
        angles = [0.0, 1e-10, 1e-6, 0.5, math.pi - 1e-2, math.pi - 1e-5, math.pi - 1e-7, math.pi]
        for axis in axes:
            for angle in angles:
                r = axis_angle_to_rot(axis, angle)
                rv = rot_to_rotvec(r)
                self.assertTrue(np.all(np.isfinite(rv)))
                r_back = rotvec_to_rot(rv)
                err = rotation_error_rad(r, r_back)
                self.assertLess(err, 1e-7, f"Roundtrip failed for axis={axis}, angle={angle}: err={err}")
                q = rot_to_quat_xyzw(r)
                r_q = quat_xyzw_to_rot(q)
                self.assertLess(rotation_error_rad(r, r_q), 1e-7)

    def test_rejects_invalid_rotations_and_quaternions(self) -> None:
        # Reflection (det = -1) is O(3) but NOT SO(3).
        reflection = np.diag([1.0, 1.0, -1.0])
        with self.assertRaises(ValueError):
            validate_rotation_matrix(reflection)
        # Non-orthogonal matrix.
        with self.assertRaises(ValueError):
            validate_rotation_matrix(np.eye(3) * 2.0)
        # Zero / non-unit / NaN quaternions.
        for bad_q in ((0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0), (math.nan, 0.0, 0.0, 1.0)):
            with self.assertRaises(ValueError):
                quat_xyzw_to_rot(bad_q)

    def test_touch_pose_units_and_validation(self) -> None:
        p_mm = PoseSE3.from_touch_pose((125.0, -50.0, 200.0), (0.0, 0.0, 0.0, 1.0), units="mm", frame_id="/map")
        p_m = PoseSE3.from_touch_pose((0.125, -0.050, 0.200), (0.0, 0.0, 0.0, 1.0), units="m", frame_id="/map")
        self.assertTrue(np.allclose(p_mm.position_vec, p_m.position_vec, atol=1e-12))
        with self.assertRaises(ValueError):
            PoseSE3.from_touch_pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), units="cm")
        with self.assertRaises(ValueError):
            PoseSE3.from_touch_pose((math.inf, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), units="m")

    def test_from_matrix_validates_shape_and_bottom_row(self) -> None:
        with self.assertRaises(ValueError):
            PoseSE3.from_matrix(np.eye(3))
        bad_bottom = np.eye(4)
        bad_bottom[3, 0] = 0.5
        with self.assertRaises(ValueError):
            PoseSE3.from_matrix(bad_bottom)


class TestRelativePose6DMapper(unittest.TestCase):
    def setUp(self) -> None:
        # Non-trivial SO(3) Touch -> UR base alignment (90 deg around Z, then 20 deg around X).
        r_mat = rpy_to_rot(math.radians(20.0), 0.0, math.radians(90.0))
        self.r_align = tuple(tuple(float(v) for v in row) for row in r_mat)
        self.cfg = MappingConfig(
            target_mode="pose_6d",
            position_scale=0.5,
            r_align=self.r_align,
            touch_pose_frame_id="/map",
            ur_tcp_frame_id="base",
        )
        self.mapper = RelativePose6DMapper(self.cfg)
        self.t0 = PoseSE3.from_position_rot(
            (0.05, -0.02, 0.10),
            rpy_to_rot(0.2, -0.3, 0.4),
            frame_id="/map",
        )
        self.r0 = PoseSE3.from_position_rot(
            (0.15, -0.25, 0.32),
            rpy_to_rot(-0.5, 0.6, -1.1),
            frame_id="base",
        )

    def test_exact_coupled_6d_formula_and_direction(self) -> None:
        anchored = self.mapper.establish_neutral(self.t0, self.r0)
        self.assertTrue(np.allclose(anchored.position_vec, self.r0.position_vec, atol=1e-12))
        self.assertLess(rotation_error_rad(anchored.rotation_matrix, self.r0.rotation_matrix), 1e-12)

        t1 = PoseSE3.from_position_rot(
            (0.09, 0.04, 0.13),
            rpy_to_rot(0.7, 0.25, -0.35),
            frame_id="/map",
        )
        out = self.mapper.update(t1)

        r_align_np = np.asarray(self.r_align, dtype=np.float64)
        expected_p = self.r0.position_vec + 0.5 * (r_align_np @ (t1.position_vec - self.t0.position_vec))
        expected_r = r_align_np @ (t1.rotation_matrix @ self.t0.rotation_matrix.T) @ r_align_np.T @ self.r0.rotation_matrix

        self.assertTrue(np.allclose(out.position_vec, expected_p, atol=1e-12))
        self.assertLess(rotation_error_rad(out.rotation_matrix, expected_r), 1e-12)
        self.assertEqual(out.frame_id, "base")

    def test_quaternion_sign_flip_produces_identical_continuous_target(self) -> None:
        self.mapper.establish_neutral(self.t0, self.r0)
        t1 = PoseSE3.from_position_rot((0.08, -0.01, 0.12), rpy_to_rot(0.5, -0.2, 0.8), frame_id="/map")
        out_pos = self.mapper.update(t1)

        q_flip = tuple(-v for v in t1.quaternion_xyzw)
        t1_flipped = PoseSE3(position_m=t1.position_m, quaternion_xyzw=q_flip, frame_id="/map")
        out_neg = self.mapper.update(t1_flipped)

        self.assertTrue(np.allclose(out_pos.position_vec, out_neg.position_vec, atol=1e-12))
        self.assertLess(rotation_error_rad(out_pos.rotation_matrix, out_neg.rotation_matrix), 1e-12)
        # Hemisphere continuity preserved (dot product > 0.9999).
        self.assertGreater(float(np.dot(out_pos.quaternion_xyzw, out_neg.quaternion_xyzw)), 0.9999)

    def test_rotation_across_pi_without_jump(self) -> None:
        self.mapper.establish_neutral(self.t0, self.r0)
        prev_r = self.r0.rotation_matrix
        # Rotate continuously by 200 deg around an oblique axis (crosses pi).
        axis = np.array([0.5, -0.6, 0.62], dtype=np.float64)
        for deg in range(5, 205, 5):
            r_delta = axis_angle_to_rot(axis, math.radians(deg))
            t_cur = PoseSE3.from_position_rot(
                self.t0.position_vec,
                r_delta @ self.t0.rotation_matrix,
                frame_id="/map",
            )
            out = self.mapper.update(t_cur)
            step_rot = rotation_error_rad(out.rotation_matrix, prev_r)
            self.assertAlmostEqual(step_rot, math.radians(5.0), places=5)
            prev_r = out.rotation_matrix

    def test_orientation_lock_unlock_zero_jump(self) -> None:
        self.mapper.establish_neutral(self.t0, self.r0)
        t1 = PoseSE3.from_position_rot((0.07, 0.0, 0.11), rpy_to_rot(0.4, -0.1, 0.5), frame_id="/map")
        before_lock = self.mapper.update(t1)

        held = self.mapper.set_orientation_lock(True, current_touch=t1)
        self.assertLess(rotation_error_rad(held.rotation_matrix, before_lock.rotation_matrix), 1e-12)

        # While locked, translation still follows, orientation stays frozen even on large Touch rotation.
        t2 = PoseSE3.from_position_rot((0.11, 0.03, 0.14), rpy_to_rot(1.5, -0.8, 2.0), frame_id="/map")
        during_lock = self.mapper.update(t2)
        self.assertGreater(float(np.linalg.norm(during_lock.position_vec - before_lock.position_vec)), 0.01)
        self.assertLess(rotation_error_rad(during_lock.rotation_matrix, before_lock.rotation_matrix), 1e-12)

        # Unlocking re-anchors orientation seamlessly -> zero jump on same Touch pose.
        self.mapper.set_orientation_lock(False, current_touch=t2)
        after_unlock = self.mapper.update(t2)
        self.assertTrue(np.allclose(after_unlock.position_vec, during_lock.position_vec, atol=1e-12))
        self.assertLess(rotation_error_rad(after_unlock.rotation_matrix, during_lock.rotation_matrix), 1e-12)

        # Subsequent small Touch rotation moves smoothly from locked orientation.
        t3 = PoseSE3.from_position_rot(
            t2.position_vec,
            axis_angle_to_rot((0.0, 0.0, 1.0), 0.1) @ t2.rotation_matrix,
            frame_id="/map",
        )
        after_step = self.mapper.update(t3)
        self.assertAlmostEqual(rotation_error_rad(after_step.rotation_matrix, after_unlock.rotation_matrix), 0.1, places=6)

    def test_clutch_and_reanchor_zero_jump(self) -> None:
        self.mapper.establish_neutral(self.t0, self.r0)
        t1 = PoseSE3.from_position_rot((0.08, 0.01, 0.12), rpy_to_rot(0.5, -0.1, 0.7), frame_id="/map")
        before_clutch = self.mapper.update(t1)

        self.mapper.disengage_clutch()
        # Move Touch far away while clutched -> robot target MUST stay frozen.
        t_far = PoseSE3.from_position_rot((-0.20, 0.15, -0.05), rpy_to_rot(-1.2, 0.9, 2.2), frame_id="/map")
        clutched = self.mapper.update(t_far)
        self.assertTrue(np.allclose(clutched.position_vec, before_clutch.position_vec, atol=1e-12))
        self.assertLess(rotation_error_rad(clutched.rotation_matrix, before_clutch.rotation_matrix), 1e-12)

        # Re-engage clutch / re-anchor at t_far -> zero jump!
        reanchored = self.mapper.engage_clutch(t_far)
        self.assertTrue(np.allclose(reanchored.position_vec, before_clutch.position_vec, atol=1e-12))
        self.assertLess(rotation_error_rad(reanchored.rotation_matrix, before_clutch.rotation_matrix), 1e-12)

        after = self.mapper.update(t_far)
        self.assertTrue(np.allclose(after.position_vec, before_clutch.position_vec, atol=1e-12))
        self.assertLess(rotation_error_rad(after.rotation_matrix, before_clutch.rotation_matrix), 1e-12)

    def test_rejects_mismatched_frame_id(self) -> None:
        wrong_touch = PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="wrong_frame")
        with self.assertRaises(ValueError):
            self.mapper.establish_neutral(wrong_touch, self.r0)

    def test_omni_state_driver_orientation_basis_correction_aligns_all_3d_axes(self) -> None:
        """Verify exact Rx(+pi/2) basis fix against literal omni_state.cpp + OpenHaptics math."""

        def hdu_quat_from_matrix(m: np.ndarray) -> tuple[float, float, float, float]:
            r = m[:3, :3]
            trace = float(r[0, 0] + r[1, 1] + r[2, 2])
            if trace > 0.0:
                root = math.sqrt(trace + 1.0)
                w = 0.5 * root
                root = 0.5 / root
                x = float((r[1, 2] - r[2, 1]) * root)
                y = float((r[2, 0] - r[0, 2]) * root)
                z = float((r[0, 1] - r[1, 0]) * root)
            else:
                nxt = (1, 2, 0)
                i = 0
                if r[1, 1] > r[0, 0]:
                    i = 1
                if r[2, 2] > r[i, i]:
                    i = 2
                j, k = nxt[i], nxt[nxt[i]]
                root = math.sqrt(float(r[i, i] - r[j, j] - r[k, k] + 1.0))
                q = [0.0, 0.0, 0.0]
                q[i] = 0.5 * root
                root = 0.5 / root
                w = float((r[j, k] - r[k, j]) * root)
                q[j] = float((r[i, j] + r[j, i]) * root)
                q[k] = float((r[i, k] + r[k, i]) * root)
                x, y, z = q
            return (x, y, z, w)

        def publish_omni_state_pose(r_hd: np.ndarray, t_hd_m: np.ndarray) -> PoseSE3:
            # Literal omni_state.cpp:276-286:
            #   pos_pub = (Tx, -Tz, Ty)
            #   M_pub = rotation_offset * R_HD^T (row-vector hduMatrix storage)
            pos_pub = (float(t_hd_m[0]), float(-t_hd_m[2]), float(t_hd_m[1]))
            m_rot = r_hd.T
            rot_offset = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
            q_xyzw = hdu_quat_from_matrix(rot_offset @ m_rot)
            return PoseSE3.from_touch_pose(pos_pub, q_xyzw, units="m", frame_id="/map")

        r_hd_to_map = np.asarray(OMNI_STATE_ROT_TO_MAP_BASIS, dtype=np.float64)
        r_align_np = rpy_to_rot(0.0, 0.0, math.pi / 2.0)  # arbitrary non-identity station alignment
        r_align_t = tuple(tuple(float(v) for v in row) for row in r_align_np)

        mapper_unfixed = RelativePose6DMapper(
            MappingConfig(target_mode="pose_6d", position_scale=1.0, r_align=r_align_t, touch_rot_basis=IDENTITY_ROT_3X3)
        )
        mapper_fixed = RelativePose6DMapper(MappingConfig.for_omni_state_driver(r_align=r_align_t))

        r0_hd = axis_angle_to_rot((0.2, 0.8, -0.5), 0.73)
        t0_hd = np.array([0.01, 0.02, 0.03])
        touch_0 = publish_omni_state_pose(r0_hd, t0_hd)
        mapper_unfixed.establish_neutral(touch_0, self.r0)
        mapper_fixed.establish_neutral(touch_0, self.r0)
        snap = mapper_fixed.anchor_snapshot()
        self.assertIsNotNone(snap)
        assert snap is not None
        self.assertEqual(snap.touch_rot_basis, OMNI_STATE_ROT_TO_MAP_BASIS)
        self.assertEqual(snap.to_dict()["touch_rot_basis"], [list(row) for row in OMNI_STATE_ROT_TO_MAP_BASIS])

        # Test translation + rotation about the SAME physical axes (+X, +Y, +Z, arbitrary 3D) in /map.
        for axis_map in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (0.4, -0.6, 0.7)):
            u_map = np.asarray(axis_map, dtype=np.float64)
            u_map /= np.linalg.norm(u_map)
            u_hd = r_hd_to_map.T @ u_map
            t1_hd = t0_hd + 0.05 * u_hd
            r1_hd = axis_angle_to_rot(u_hd, 0.40) @ r0_hd
            touch_1 = publish_omni_state_pose(r1_hd, t1_hd)

            out_fixed = mapper_fixed.update(touch_1)
            out_unfixed = mapper_unfixed.update(touch_1)

            expected_dir_ur = r_align_np @ u_map
            actual_pos_dir_ur = (out_fixed.position_vec - self.r0.position_vec) / 0.05
            actual_rot_fixed = rot_to_rotvec(out_fixed.rotation_matrix @ self.r0.rotation_matrix.T)
            actual_rot_unfixed = rot_to_rotvec(out_unfixed.rotation_matrix @ self.r0.rotation_matrix.T)

            self.assertTrue(np.allclose(actual_pos_dir_ur, expected_dir_ur, atol=1e-12))
            self.assertTrue(np.allclose(actual_rot_fixed, 0.40 * expected_dir_ur, atol=1e-12))
            # Confirm unfixed mapper suffers a 90-degree axis error on +Y (forward) and +Z (up)!
            if axis_map in ((0.0, 1.0, 0.0), (0.0, 0.0, 1.0)):
                self.assertGreater(float(np.linalg.norm(actual_rot_unfixed - 0.40 * expected_dir_ur)), 0.5)

        # Verify orientation lock & clutch re-anchor remain zero-jump with non-identity touch_rot_basis.
        t_cur = publish_omni_state_pose(axis_angle_to_rot((0.0, 1.0, 0.0), 0.3) @ r0_hd, t0_hd + np.array([0.02, 0.01, -0.02]))
        before = mapper_fixed.update(t_cur)
        mapper_fixed.set_orientation_lock(True, current_touch=t_cur)
        t_rot = publish_omni_state_pose(axis_angle_to_rot((0.3, -0.5, 0.8), 1.1) @ r0_hd, t0_hd + np.array([0.04, 0.02, -0.01]))
        locked = mapper_fixed.update(t_rot)
        self.assertLess(rotation_error_rad(locked.rotation_matrix, before.rotation_matrix), 1e-12)
        mapper_fixed.set_orientation_lock(False, current_touch=t_rot)
        unlocked = mapper_fixed.update(t_rot)
        self.assertLess(rotation_error_rad(unlocked.rotation_matrix, locked.rotation_matrix), 1e-12)

    def test_estimate_touch_alignment_from_axes_recovers_r_align_and_omni_basis(self) -> None:
        r_align_true = rpy_to_rot(0.15, -0.25, 1.2)
        r_basis_true = np.asarray(OMNI_STATE_ROT_TO_MAP_BASIS, dtype=np.float64)
        r_rot_true = r_align_true @ r_basis_true

        ur_axes = [
            np.array([1.0, 0.0, 0.0]),
            np.array([0.0, 1.0, 0.0]),
            np.array([0.0, 0.0, 1.0]),
        ]
        # Synthetic Touch observations corresponding to exact +X/+Y/+Z UR base motions:
        pos_deltas_touch = [0.06 * (r_align_true.T @ a) for a in ur_axes]
        rot_deltas_touch = [axis_angle_to_rot(r_rot_true.T @ a, 0.45) for a in ur_axes]

        est = estimate_touch_alignment_from_axes(
            pos_deltas_touch, ur_axes, rot_deltas_touch, ur_axes
        )
        self.assertLess(rotation_error_rad(np.asarray(est.r_align), r_align_true), 1e-12)
        self.assertLess(rotation_error_rad(np.asarray(est.touch_rot_basis), r_basis_true), 1e-12)
        self.assertLess(est.max_pos_axis_error_deg, 1e-10)
        self.assertLess(est.max_rot_axis_error_deg, 1e-10)
        self.assertLess(est.deviation_from_omni_state_basis_deg, 1e-10)

        # Noisy human probes (~2-3 deg hand jitter) still yield proper SO(3) with low error.
        rng = np.random.default_rng(7)
        noisy_pos = [d + rng.normal(0.0, 0.0015, size=3) for d in pos_deltas_touch]
        noisy_rot = [axis_angle_to_rot((r_rot_true.T @ a) + rng.normal(0.0, 0.03, size=3), 0.45) for a in ur_axes]
        est_noisy = estimate_touch_alignment_from_axes(noisy_pos, ur_axes, noisy_rot, ur_axes)
        validate_rotation_matrix(est_noisy.r_align)
        validate_rotation_matrix(est_noisy.touch_rot_basis)
        self.assertLess(est_noisy.deviation_from_omni_state_basis_deg, 5.0)

        # Reject coplanar / degenerate probes or tiny displacements.
        coplanar = [np.array([0.05, 0.0, 0.0]), np.array([0.0, 0.05, 0.0]), np.array([0.05, 0.05, 0.0])]
        with self.assertRaises(ValueError):
            estimate_touch_alignment_from_axes(coplanar, ur_axes, rot_deltas_touch, ur_axes)
        with self.assertRaises(ValueError):
            estimate_touch_alignment_from_axes(
                [np.array([1e-5, 0.0, 0.0]), pos_deltas_touch[1], pos_deltas_touch[2]],
                ur_axes,
                rot_deltas_touch,
                ur_axes,
            )

    def test_ballistic_mouse_like_scaling_slow_precision_vs_fast_reach(self) -> None:
        cfg = MappingConfig(
            target_mode="pose_6d",
            ballistic_scaling=True,
            min_position_scale=0.45,
            max_position_scale=2.0,
            ballistic_low_speed_m_s=0.025,
            ballistic_high_speed_m_s=0.20,
            r_align=self.r_align,
        )
        mapper = RelativePose6DMapper(cfg)
        r_align_np = np.asarray(self.r_align, dtype=np.float64)

        # 1) Slow fine grasp: 20 steps of 0.15 mm every 10 ms (15 mm/s < 25 mm/s) -> exact k_min = 0.45.
        mapper.establish_neutral(self.t0, self.r0, source_ts=100.0)
        for step in range(1, 21):
            t_cur = PoseSE3.from_position_rot(
                self.t0.position_vec + np.array([0.00015 * step, 0.0, 0.0]),
                self.t0.rotation_matrix,
                frame_id="/map",
            )
            # Pure preview must NOT mutate smoothed speed or last_target.
            prev_preview = mapper.preview(t_cur, source_ts=100.0 + 0.01 * step)
            self.assertTrue(np.allclose(prev_preview.position_vec, mapper.preview(t_cur, source_ts=100.0 + 0.01 * step).position_vec))
            out_slow = mapper.update(t_cur, source_ts=100.0 + 0.01 * step)
            self.assertAlmostEqual(mapper.last_effective_scale, 0.45, places=9)
        slow_travel = out_slow.position_vec - self.r0.position_vec
        expected_slow = 0.45 * (r_align_np @ np.array([0.003, 0.0, 0.0]))
        self.assertTrue(np.allclose(slow_travel, expected_slow, atol=1e-12))

        # 2) Fast tabletop reach: 20 steps of 3.0 mm every 10 ms (300 mm/s > 200 mm/s) -> ramps to k_max = 2.0.
        mapper.establish_neutral(self.t0, self.r0, source_ts=200.0)
        for step in range(1, 21):
            t_cur = PoseSE3.from_position_rot(
                self.t0.position_vec + np.array([0.003 * step, 0.0, 0.0]),
                self.t0.rotation_matrix,
                frame_id="/map",
            )
            out_fast = mapper.update(t_cur, source_ts=200.0 + 0.01 * step)
        self.assertAlmostEqual(mapper.last_effective_scale, 2.0, places=6)
        fast_travel_m = float(np.linalg.norm(out_fast.position_vec - self.r0.position_vec))
        # 60 mm Touch sweep yields > 105 mm robot travel (vs 27 mm at k_min=0.45).
        self.assertGreater(fast_travel_m, 0.105)

        # Invalid ballistic bounds rejected.
        with self.assertRaises(ValueError):
            MappingConfig(ballistic_scaling=True, min_position_scale=2.2, max_position_scale=1.0).validate()
        with self.assertRaises(ValueError):
            MappingConfig(ballistic_scaling=True, ballistic_low_speed_m_s=0.2, ballistic_high_speed_m_s=0.1).validate()

        # 3) Zero upward Z ratcheting when ballistic_z_linear_scale is set:
        # 5 cycles of fast-up (250 mm/s) + slow-down (15 mm/s) return to exact starting Z,
        # and a slow 67 mm drop from Z=+100 mm reaches Z=0.0 mm tabletop deterministically.
        cfg_z = MappingConfig(
            target_mode="pose_6d",
            ballistic_scaling=True,
            min_position_scale=0.45,
            max_position_scale=1.8,
            ballistic_z_linear_scale=1.5,
            r_align=IDENTITY_ROT_3X3,
        )
        mz = RelativePose6DMapper(cfg_z)
        r_table_ready = PoseSE3.from_position_rot((0.0, -0.30, 0.10), np.eye(3), frame_id="base")
        t_start = PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")
        mz.establish_neutral(t_start, r_table_ready, source_ts=300.0)
        ts = 300.0
        for _ in range(5):
            # Fast up +50 mm at 250 mm/s
            for s in range(1, 21):
                ts += 0.01
                out_z = mz.update(PoseSE3.from_position_rot((0.0, 0.0, 0.0025 * s), np.eye(3), frame_id="/map"), source_ts=ts)
            # Slow down -50 mm at 15 mm/s
            for s in range(1, 335):
                ts += 0.01
                z_cur = max(0.0, 0.05 - 0.00015 * s)
                out_z = mz.update(PoseSE3.from_position_rot((0.0, 0.0, z_cur), np.eye(3), frame_id="/map"), source_ts=ts)
        self.assertAlmostEqual(out_z.position_m[2], 0.10, places=9)
        # Slow downward approach -67 mm at 15 mm/s -> reaches z <= 0.0 mm tabletop!
        for s in range(1, 448):
            ts += 0.01
            out_table = mz.update(PoseSE3.from_position_rot((0.0, 0.0, -0.00015 * s), np.eye(3), frame_id="/map"), source_ts=ts)
        self.assertLessEqual(out_table.position_m[2], 0.0)


class TestRelativeJointMapper(unittest.TestCase):
    def test_matches_legacy_mapping_and_unwraps_continuously(self) -> None:
        sample = (0.1, -0.2, 0.3, -0.4, 0.5, -0.6)
        self.assertEqual(list(map_touch_joints(sample)), legacy_map_touch(sample))
        shuffled_names = tuple(reversed(TOUCH_JOINT_NAMES))
        shuffled_pos = tuple(reversed(sample))
        self.assertEqual(list(map_touch_joints(shuffled_pos, shuffled_names)), legacy_map_touch(sample))

        mapper = RelativeJointMapper(scale=1.0)
        q0 = (0.5, -1.5, 1.2, -1.0, -1.5, -6.3)
        mapper.establish_neutral((0.0, 0.0, 0.0, 0.0, 0.0, 0.0), q0)
        # Step joint 6 continuously across +/-pi wrap boundary without artificial clamp or 2*pi jump.
        prev = q0[5]
        for step in range(1, 25):
            raw_angle = math.atan2(math.sin(step * 0.4), math.cos(step * 0.4))
            target = mapper.update((0.0, 0.0, 0.0, 0.0, 0.0, raw_angle))
            self.assertAlmostEqual(target[5] - prev, 0.4, places=6)
            prev = target[5]
        # Total excursion exceeds 9 rad (well past removed artificial joint bounds).
        self.assertGreater(abs(prev - q0[5]), 9.0)


if __name__ == "__main__":
    unittest.main()
