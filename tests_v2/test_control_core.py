"""Tests for mailbox freshness/regression, Ruckig planner, pacer, control core, and stop races."""

from __future__ import annotations

import math
import threading
import time
import unittest

import numpy as np

from teleop_v2.backends import FakeArmBackend
from teleop_v2.config import ControlConfig, MappingConfig, NOMINAL_DEMO_JOINTS_RAD
from teleop_v2.control_core import ArmFeedback, ControlState, TeleopControlCore, TouchInput
from teleop_v2.kinematics import UR3Kinematics
from teleop_v2.mailbox import LatestMailbox, MailboxError, PutStatus
from teleop_v2.trajectory import DeadlineMissedError, FixedRatePacer, SmoothTrajectoryPlanner
from teleop_v2.transforms import PoseSE3, axis_angle_to_rot


class _FakeClock:
    def __init__(self, mono: float = 100.0, wall: float = 1_700_000_000.0) -> None:
        self.mono = mono
        self.wall = wall

    def monotonic(self) -> float:
        return self.mono

    def time(self) -> float:
        return self.wall

    def advance(self, dt: float) -> None:
        self.mono += dt
        self.wall += dt

    def sleep(self, dt: float) -> None:
        self.advance(dt)


class TestMailboxAndTrajectory(unittest.TestCase):
    def test_mailbox_rejects_duplicate_regressive_and_stale(self) -> None:
        clk = _FakeClock()
        mb: LatestMailbox[int] = LatestMailbox(
            "sensor",
            fault_on_regression=True,
            clock_monotonic=clk.monotonic,
            clock_wall=clk.time,
        )
        out1 = mb.put(10, source_ts=clk.wall, recv_monotonic=clk.mono, seq=1)
        self.assertTrue(out1.accepted)
        self.assertEqual(out1.status, PutStatus.ACCEPTED)

        # Advance 0.20s; duplicate timestamp/seq must NOT refresh recv_monotonic!
        clk.advance(0.20)
        dup_seq = mb.put(99, source_ts=clk.wall, recv_monotonic=clk.mono, seq=1)
        self.assertFalse(dup_seq.accepted)
        self.assertEqual(dup_seq.status, PutStatus.REJECTED_DUPLICATE)
        self.assertEqual(mb.peek().value, 10)  # type: ignore[union-attr]

        dup_ts = mb.put(99, source_ts=clk.wall - 0.20, recv_monotonic=clk.mono, seq=2)
        self.assertFalse(dup_ts.accepted)
        self.assertEqual(dup_ts.status, PutStatus.REJECTED_DUPLICATE)
        self.assertEqual(mb.peek().value, 10)  # type: ignore[union-attr]

        # Advance another 0.11s -> original sample is now 0.31s old (>= 0.30s) -> stale!
        clk.advance(0.11)
        with self.assertRaises(MailboxError):
            mb.get_fresh(0.30)

        # Fresh valid sample accepted.
        out2 = mb.put(20, source_ts=clk.wall, recv_monotonic=clk.mono, seq=2)
        self.assertTrue(out2.accepted)
        self.assertEqual(mb.get_fresh(0.30).value, 20)

        # Backward timestamp -> rejected AND latches error when fault_on_regression=True.
        reg = mb.put(30, source_ts=clk.wall - 0.05, recv_monotonic=clk.mono, seq=3)
        self.assertFalse(reg.accepted)
        self.assertEqual(reg.status, PutStatus.REJECTED_REGRESSIVE)
        self.assertIsNotNone(mb.latched_error)
        with self.assertRaises(MailboxError):
            mb.get_fresh(0.30)

        # Future timestamp -> rejected WITHOUT advancing _last_source_ts cursor, and latches error!
        mb.clear_error()
        clk.advance(0.01)
        prev_ts = mb.peek().source_ts  # type: ignore[union-attr]
        fut = mb.put(40, source_ts=clk.wall + 2.0, recv_monotonic=clk.mono, seq=4)
        self.assertFalse(fut.accepted)
        self.assertEqual(fut.status, PutStatus.REJECTED_INVALID)
        self.assertIsNotNone(mb.latched_error)
        # Cursor was NOT polluted by future timestamp: after clearing error, normal sample at clk.wall succeeds!
        mb.clear_error()
        self.assertEqual(mb.peek().source_ts, prev_ts)  # type: ignore[union-attr]
        ok_after = mb.put(50, source_ts=clk.wall, recv_monotonic=clk.mono, seq=4)
        self.assertTrue(ok_after.accepted)
        self.assertEqual(mb.get_fresh(0.30).value, 50)

        # Backward explicit recv_monotonic -> rejected as regressive.
        reg_recv = mb.put(60, source_ts=clk.wall + 0.0, recv_monotonic=clk.mono - 0.5, seq=5)
        self.assertFalse(reg_recv.accepted)
        self.assertEqual(reg_recv.status, PutStatus.REJECTED_REGRESSIVE)

    def test_planner_separates_candidate_from_commit_and_enforces_limits(self) -> None:
        cfg = ControlConfig()
        q0 = (0.0,) * 6
        planner = SmoothTrajectoryPlanner(q0, cfg)
        goal = (0.2, -0.15, 0.1, -0.1, 0.12, -0.18)

        # Uncommitted candidate must NEVER mutate committed state.
        cand1 = planner.plan_candidate(goal)
        self.assertEqual(planner.committed_position, q0)
        self.assertEqual(planner.committed_velocity, (0.0,) * 6)
        cand2 = planner.plan_candidate(goal)
        self.assertEqual(cand1.position, cand2.position)

        # Run 300 committed steps and check velocity/acceleration/jerk bounds.
        prev_a = (0.0,) * 6
        max_v = max_a = max_j = 0.0
        for _ in range(300):
            step = planner.plan_candidate(goal)
            planner.commit(step)
            max_v = max(max_v, max(abs(v) for v in step.velocity))
            max_a = max(max_a, max(abs(a) for a in step.acceleration))
            jerk = tuple((a - pa) / cfg.period_s for a, pa in zip(step.acceleration, prev_a))
            max_j = max(max_j, max(abs(j) for j in jerk))
            prev_a = step.acceleration
        self.assertLessEqual(max_v, cfg.max_velocity_rad_s + 1e-7)
        self.assertLessEqual(max_a, cfg.max_acceleration_rad_s2 + 1e-7)
        self.assertLessEqual(max_j, cfg.max_jerk_rad_s3 + 1e-6)

    def test_pacer_no_catchup_burst_and_deadline_detection(self) -> None:
        clk = _FakeClock()
        pacer = FixedRatePacer(0.008, 0.016, clock_monotonic=clk.monotonic, sleep_fn=clk.sleep)
        t0, gap0 = pacer.wait_next()
        self.assertIsNone(gap0)
        # Normal cycle sleeps to 0.008s.
        t1, gap1 = pacer.wait_next()
        self.assertAlmostEqual(gap1, 0.008, places=9)  # type: ignore[arg-type]
        # Slight jitter (+0.010s over due, within 0.016s limit): anchors next cycle at actual wake time.
        clk.advance(0.018)
        t2, gap2 = pacer.wait_next()
        self.assertAlmostEqual(gap2, 0.018, places=9)  # type: ignore[arg-type]
        # Next cycle must sleep full 0.008s from t2 (NO compressed catch-up burst!).
        t3, gap3 = pacer.wait_next()
        self.assertAlmostEqual(gap3, 0.008, places=9)  # type: ignore[arg-type]
        self.assertAlmostEqual(t3 - t2, 0.008, places=9)
        # Overrun > 0.016s raises DeadlineMissedError.
        clk.advance(0.030)
        with self.assertRaises(DeadlineMissedError):
            pacer.wait_next()


class TestTeleopControlCore(unittest.TestCase):
    def _make_core(
        self,
        *,
        clk: _FakeClock,
        target_mode: str = "pose_6d",
        arm_backend: FakeArmBackend | None = None,
        control_cfg: ControlConfig | None = None,
    ) -> tuple[TeleopControlCore, FakeArmBackend, LatestMailbox[ArmFeedback], LatestMailbox[TouchInput]]:
        cfg = control_cfg or ControlConfig(
            rate_hz=125.0,
            max_duration_s=5.0,
            gripper_enabled=False,
            recording_enabled=False,
        )
        mcfg = MappingConfig(target_mode=target_mode, position_scale=0.5, joint_scale=0.5)
        kin = UR3Kinematics()
        backend = arm_backend or FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0, clock_monotonic=clk.monotonic)
        arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox(
            "arm", fault_on_regression=True, clock_monotonic=clk.monotonic, clock_wall=clk.time
        )
        touch_mb: LatestMailbox[TouchInput] = LatestMailbox(
            "touch", fault_on_regression=True, clock_monotonic=clk.monotonic, clock_wall=clk.time
        )
        core = TeleopControlCore(
            control_config=cfg,
            mapping_config=mcfg,
            kinematics=kin,
            arm_backend=backend,
            arm_mailbox=arm_mb,
            touch_mailbox=touch_mb,
            clock_monotonic=clk.monotonic,
            clock_wall=clk.time,
            sleep_fn=clk.sleep,
        )
        return core, backend, arm_mb, touch_mb

    def _seed_fresh(
        self,
        clk: _FakeClock,
        backend: FakeArmBackend,
        arm_mb: LatestMailbox[ArmFeedback],
        touch_mb: LatestMailbox[TouchInput],
        pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
        rot_angle: float = 0.0,
    ) -> None:
        r = axis_angle_to_rot((0.0, 0.0, 1.0), rot_angle)
        pose = PoseSE3.from_position_rot(pos, r, frame_id="/map")
        arm_mb.put(backend.read_feedback(), source_ts=clk.wall, recv_monotonic=clk.mono)
        touch_mb.put(TouchInput(pose=pose, joints=(0.0,) * 6), source_ts=clk.wall, recv_monotonic=clk.mono)

    def test_90_second_round_pauses_at_boundary_without_another_send(self) -> None:
        clk = _FakeClock()
        cfg = ControlConfig(max_duration_s=90.0, gripper_enabled=False, recording_enabled=False)
        core, backend, arm_mb, touch_mb = self._make_core(clk=clk, control_cfg=cfg)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()
        clk.advance(89.99)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.ik_worker.step_once()
        self.assertTrue(core.step_once(use_pacer=False).committed)
        self.assertEqual(core.state, ControlState.ARMED)
        sent = backend.send_count
        clk.advance(.02)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        self.assertFalse(core.step_once(use_pacer=False).committed)
        self.assertEqual(core.state, ControlState.PAUSED)
        self.assertEqual(backend.send_count, sent)
        self.assertIn("90.0s", core.pause_reason)

    def test_startup_paused_tracking_gap_and_no_auto_recovery(self) -> None:
        clk = _FakeClock()
        core, backend, arm_mb, touch_mb = self._make_core(clk=clk)
        self.assertEqual(core.state, ControlState.PAUSED)

        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()
        self.assertEqual(core.state, ControlState.ARMED)

        # Normal tick commits.
        clk.advance(0.008)
        self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(0.01, 0.0, 0.0), rot_angle=0.05)
        self.assertTrue(core.ik_worker.step_once())
        rep = core.step_once()
        self.assertTrue(rep.committed)
        self.assertEqual(core.state, ControlState.ARMED)

        # Inject > 0.08 rad tracking gap between actual and last committed!
        clk.advance(0.008)
        bad_q = list(backend.q)
        bad_q[0] += 0.085
        backend.set_actual_state(bad_q)
        self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(0.01, 0.0, 0.0), rot_angle=0.05)
        rep_fault = core.step_once()
        self.assertFalse(rep_fault.committed)
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertIn("Tracking gap exceeded", core.fault_reason or "")
        self.assertGreaterEqual(backend.stop_count, 1)

        # Fresh comms returning NEVER auto-arms!
        clk.advance(0.008)
        backend.set_actual_state(NOMINAL_DEMO_JOINTS_RAD)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        rep_after = core.step_once()
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertFalse(rep_after.committed)

        # clear_fault transitions FAULT -> PAUSED (never ARMED).
        core.clear_fault("inspected")
        self.assertEqual(core.state, ControlState.PAUSED)
        self.assertEqual(core.pause_reason, "inspected")

    def test_failed_send_never_commits_candidate(self) -> None:
        clk = _FakeClock()
        backend = FakeArmBackend(
            NOMINAL_DEMO_JOINTS_RAD,
            follow_alpha=1.0,
            return_false_on_send=True,
            clock_monotonic=clk.monotonic,
        )
        core, _, arm_mb, touch_mb = self._make_core(clk=clk, arm_backend=backend)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()
        initial_committed = core.last_committed_q

        clk.advance(0.008)
        self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(0.02, -0.01, 0.01), rot_angle=0.1)
        core.ik_worker.step_once()
        rep = core.step_once()

        self.assertFalse(rep.committed)
        self.assertEqual(core.state, ControlState.FAULT)
        # Candidate was generated and differs from initial, yet committed_q remained unchanged!
        self.assertIsNotNone(rep.candidate_q)
        self.assertEqual(core.last_committed_q, initial_committed)
        self.assertEqual(core.committed_ticks, 0)
        # Because send_servo_j was attempted, stop_servo MUST still have been called.
        self.assertEqual(backend.stop_count, 1)

    def test_regressive_touch_timestamp_and_unreachable_ik_fault_immediately(self) -> None:
        clk = _FakeClock()
        core, backend, arm_mb, touch_mb = self._make_core(clk=clk)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()

        # Backward timestamp on Touch -> latched error -> immediately faults core!
        clk.advance(0.008)
        arm_mb.put(backend.read_feedback(), source_ts=clk.wall, recv_monotonic=clk.mono)
        reg_out = touch_mb.put(
            TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
            source_ts=clk.wall - 0.5,
            recv_monotonic=clk.mono,
        )
        self.assertEqual(reg_out.status, PutStatus.REJECTED_REGRESSIVE)
        rep = core.step_once()
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertFalse(rep.committed)

        # Clear fault, re-arm, then command unreachable 3 m displacement -> IK faults core!
        core.clear_fault()
        touch_mb.reset()
        arm_mb.reset()
        clk.advance(0.01)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()
        clk.advance(0.008)
        self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(6.0, 0.0, 0.0))
        self.assertFalse(core.ik_worker.step_once())
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertIn("IK unreachable", core.fault_reason or "")

    def test_stale_feedback_faults_and_duration_limit_pauses(self) -> None:
        clk = _FakeClock()
        cfg = ControlConfig(rate_hz=125.0, max_duration_s=0.05, gripper_enabled=False, recording_enabled=False)
        core, backend, arm_mb, touch_mb = self._make_core(clk=clk, control_cfg=cfg)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()

        # Advance past max_duration_s (0.05s) while keeping samples fresh -> clean PAUSED.
        for _ in range(8):
            clk.advance(0.008)
            self._seed_fresh(clk, backend, arm_mb, touch_mb)
            core.ik_worker.step_once()
            core.step_once()
        self.assertEqual(core.state, ControlState.PAUSED)
        self.assertIn("duration limit", core.pause_reason)

        # Re-arm and let feedback go stale (>= 0.30s) -> FAULT.
        cfg2 = ControlConfig(rate_hz=125.0, max_duration_s=5.0, gripper_enabled=False, recording_enabled=False)
        core2, backend2, arm_mb2, touch_mb2 = self._make_core(clk=clk, control_cfg=cfg2)
        self._seed_fresh(clk, backend2, arm_mb2, touch_mb2)
        core2.arm()
        clk.advance(0.31)
        rep = core2.step_once()
        self.assertEqual(core2.state, ControlState.FAULT)
        self.assertFalse(rep.committed)

    def test_pause_race_never_sends_servo_after_stop(self) -> None:
        """Repeatedly race concurrent pause/fault requests against servo ticks."""
        for trial in range(20):
            stop_trigger = threading.Event()
            core_holder: list[TeleopControlCore] = []

            def on_send(_q: tuple[float, ...]) -> None:
                if not stop_trigger.is_set():
                    stop_trigger.set()
                    # Trigger pause from a separate thread right during send_servo_j!
                    threading.Thread(
                        target=lambda: core_holder[0].request_pause(f"race_pause_{trial}"),
                        daemon=True,
                    ).start()
                    time.sleep(0.001)

            backend = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0, on_send_hook=on_send)
            arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox("arm", fault_on_regression=True)
            touch_mb: LatestMailbox[TouchInput] = LatestMailbox("touch", fault_on_regression=True)
            cfg = ControlConfig(rate_hz=125.0, max_duration_s=5.0, gripper_enabled=False, recording_enabled=False)
            core = TeleopControlCore(
                control_config=cfg,
                mapping_config=MappingConfig(),
                kinematics=UR3Kinematics(),
                arm_backend=backend,
                arm_mailbox=arm_mb,
                touch_mailbox=touch_mb,
            )
            core_holder.append(core)

            now_m, now_w = time.monotonic(), time.time()
            arm_mb.put(backend.read_feedback(), source_ts=now_w - 0.01, recv_monotonic=now_m)
            touch_mb.put(
                TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
                source_ts=now_w - 0.01,
                recv_monotonic=now_m,
            )
            core.arm()

            # Hammer step_once from loop while pause thread concurrently interrupts.
            # Keep strictly advancing source_ts <= wall clock (never inject future timestamps).
            base_w = now_w - 0.005
            for k in range(30):
                now_m = time.monotonic()
                ts = min(time.time(), base_w + (k + 1) * 1e-5)
                arm_mb.put(backend.read_feedback(), source_ts=ts, recv_monotonic=now_m)
                touch_mb.put(
                    TouchInput(pose=PoseSE3.from_position_rot((0.001 * k, 0.0, 0.0), np.eye(3), frame_id="/map")),
                    source_ts=ts,
                    recv_monotonic=now_m,
                )
                core.ik_worker.step_once()
                core.step_once()
                if core.state != ControlState.ARMED:
                    # Run several extra ticks after pause to ensure zero stale sends.
                    for _ in range(5):
                        core.step_once()
                    break

            events = backend.events
            stop_indices = [i for i, e in enumerate(events) if e.kind == "stop_servo"]
            self.assertEqual(len(stop_indices), 1, f"Expected exactly 1 stop_servo on trial {trial}: {events}")
            stop_idx = stop_indices[0]
            # CRITICAL INVARIANT: ZERO servo_j events may appear after stop_servo!
            after_stop = [e for e in events[stop_idx + 1 :] if e.kind == "servo_j"]
            self.assertEqual(after_stop, [], f"Stale servo_j emitted after stop_servo on trial {trial}!")

    def test_ik_inflight_clutch_lock_preserves_mapper_qseed_sync(self) -> None:
        """P1-1: Disengaging clutch during in-flight IK must NOT leave unverified target in mapper."""
        clk = _FakeClock()
        core, backend, arm_mb, touch_mb = self._make_core(clk=clk)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()

        initial_pose = core.ik_worker._pose_mapper.last_target
        assert initial_pose is not None
        ik_entered = threading.Event()
        ik_release = threading.Event()
        real_solve = core.kinematics.solve_ik

        def slow_solve(*args, **kwargs):  # type: ignore[no-untyped-def]
            ik_entered.set()
            ik_release.wait(timeout=2.0)
            return real_solve(*args, **kwargs)

        core.kinematics.solve_ik = slow_solve  # type: ignore[method-assign]
        clk.advance(0.008)
        self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(0.04, -0.02, 0.02), rot_angle=0.15)
        t_ik = threading.Thread(target=core.ik_worker.step_once, daemon=True)
        t_ik.start()
        self.assertTrue(ik_entered.wait(timeout=1.0))

        # While IK is solving off-lock, disengage clutch and verify mapper STILL holds initial verified pose!
        core.disengage_clutch()
        self.assertEqual(core.ik_worker._pose_mapper.last_target, initial_pose)
        ik_release.set()
        t_ik.join(timeout=2.0)
        # Discarded IK solve must NOT have mutated mapper or _q_seed!
        self.assertEqual(core.ik_worker._pose_mapper.last_target, initial_pose)
        self.assertEqual(core.ik_worker._q_seed, NOMINAL_DEMO_JOINTS_RAD)

    def test_arm_rejections_speed_scaling_and_pacer_deadline_fault(self) -> None:
        clk = _FakeClock()
        core, backend, arm_mb, touch_mb = self._make_core(clk=clk)

        # Calling step_once(use_pacer=True) while PAUSED must NOT fault!
        clk.advance(1.0)
        rep_paused = core.step_once(use_pacer=True)
        self.assertEqual(core.state, ControlState.PAUSED)
        self.assertFalse(rep_paused.committed)

        # Moving robot at arming is rejected.
        backend.set_actual_state(NOMINAL_DEMO_JOINTS_RAD, qd=(0.05, 0.0, 0.0, 0.0, 0.0, 0.0))
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        with self.assertRaises(RuntimeError):
            core.arm()
        self.assertEqual(core.state, ControlState.PAUSED)

        # Zero speed_scaling at arming is rejected.
        clk.advance(0.01)
        backend.set_actual_state(NOMINAL_DEMO_JOINTS_RAD, qd=(0.0,) * 6, speed_scaling=0.0)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        with self.assertRaises(RuntimeError):
            core.arm()

        # Valid arm, then runtime zero speed_scaling faults immediately.
        clk.advance(0.01)
        backend.set_actual_state(NOMINAL_DEMO_JOINTS_RAD, qd=(0.0,) * 6, speed_scaling=1.0)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()
        self.assertTrue(core.step_once(use_pacer=True).committed)

        # Overrun pacer deadline (> 16ms) -> FAULT!
        clk.advance(0.030)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        rep_dl = core.step_once(use_pacer=True)
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertFalse(rep_dl.committed)
        self.assertIn("missed deadline", core.fault_reason or "")

        # Future Touch timestamp faults core immediately!
        core.clear_fault()
        clk.advance(0.01)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()
        clk.advance(0.008)
        arm_mb.put(backend.read_feedback(), source_ts=clk.wall, recv_monotonic=clk.mono)
        touch_mb.put(
            TouchInput(pose=PoseSE3.from_position_rot((0.0, 0.0, 0.0), np.eye(3), frame_id="/map")),
            source_ts=clk.wall + 5.0,
            recv_monotonic=clk.mono,
        )
        rep_fut = core.step_once()
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertFalse(rep_fut.committed)

    def test_stop_failure_false_and_exception_latch_unconfirmed_and_require_explicit_recovery(self) -> None:
        """R1: stop_servo returning False or raising must latch FAULT + stop_unconfirmed and block re-arm/clear_fault."""
        for mode in ("false", "exception"):
            with self.subTest(stop_failure_mode=mode):
                clk = _FakeClock()
                core, backend, arm_mb, touch_mb = self._make_core(clk=clk)
                self._seed_fresh(clk, backend, arm_mb, touch_mb)
                core.arm()
                self.assertTrue(core.step_once().committed)

                stop_attempts = {"count": 0}
                fail_flag = {"fail": True}

                def flaky_stop() -> bool:
                    stop_attempts["count"] += 1
                    if fail_flag["fail"]:
                        if mode == "false":
                            return False
                        raise RuntimeError("injected CB3 stop_servo transport error")
                    return True

                backend.stop_servo = flaky_stop  # type: ignore[method-assign]

                # Pause triggers stop_servo failure -> MUST escalate to FAULT + stop_unconfirmed.
                core.request_pause("operator_pause")
                self.assertEqual(core.state, ControlState.FAULT)
                self.assertTrue(core.stop_unconfirmed)
                self.assertIsNotNone(core.stop_unconfirmed_reason)
                self.assertGreaterEqual(len(core.stop_errors), 1)
                self.assertEqual(stop_attempts["count"], 1)

                # Fresh stationary feedback arriving does NOT auto-recover or auto-arm.
                clk.advance(0.01)
                self._seed_fresh(clk, backend, arm_mb, touch_mb)
                self.assertEqual(core.state, ControlState.FAULT)
                self.assertTrue(core.stop_unconfirmed)

                # Re-arming directly is refused.
                with self.assertRaises(RuntimeError):
                    core.arm()
                self.assertEqual(core.state, ControlState.FAULT)

                # Ordinary clear_fault MUST NOT bypass stop_unconfirmed.
                with self.assertRaises(RuntimeError):
                    core.clear_fault("attempt_bypass")
                self.assertEqual(core.state, ControlState.FAULT)
                self.assertTrue(core.stop_unconfirmed)

                # Recovery without explicit physical_standstill_verified=True is rejected (software ack != physical stop).
                with self.assertRaises(ValueError):
                    core.confirm_stop_and_clear_fault(physical_standstill_verified=False)
                self.assertEqual(core.state, ControlState.FAULT)
                self.assertTrue(core.stop_unconfirmed)
                self.assertEqual(stop_attempts["count"], 1)

                # Recovery while stop_servo STILL fails makes ONE bounded attempt (no infinite retry) and stays FAULT.
                with self.assertRaises(RuntimeError):
                    core.confirm_stop_and_clear_fault(physical_standstill_verified=True)
                self.assertEqual(stop_attempts["count"], 2)
                self.assertEqual(core.state, ControlState.FAULT)
                self.assertTrue(core.stop_unconfirmed)

                # Restore stop_servo -> True, but provide MOVING arm feedback: software ack alone still refuses recovery!
                fail_flag["fail"] = False
                clk.advance(0.01)
                backend.set_actual_state(backend.read_feedback().q, qd=(0.05, 0.0, 0.0, 0.0, 0.0, 0.0))
                self._seed_fresh(clk, backend, arm_mb, touch_mb)
                with self.assertRaises(RuntimeError):
                    core.confirm_stop_and_clear_fault(physical_standstill_verified=True)
                self.assertEqual(stop_attempts["count"], 3)
                self.assertEqual(core.state, ControlState.FAULT)
                self.assertTrue(core.stop_unconfirmed)

                # Stale stationary feedback also refuses recovery!
                clk.advance(0.01)
                backend.set_actual_state(backend.read_feedback().q, qd=(0.0,) * 6)
                self._seed_fresh(clk, backend, arm_mb, touch_mb)
                clk.advance(0.40)  # now stale (> 0.30 s)
                with self.assertRaises(RuntimeError):
                    core.confirm_stop_and_clear_fault(physical_standstill_verified=True)
                self.assertEqual(core.state, ControlState.FAULT)
                self.assertTrue(core.stop_unconfirmed)

                # Fresh stationary feedback + physical_standstill_verified=True -> transitions to PAUSED (NEVER ARMED).
                self._seed_fresh(clk, backend, arm_mb, touch_mb)
                receipt = core.confirm_stop_and_clear_fault(physical_standstill_verified=True)
                self.assertEqual(receipt["state"], "PAUSED")
                self.assertTrue(receipt["software_stop_acknowledged"])
                self.assertTrue(receipt["measured_feedback_stationary"])
                self.assertTrue(receipt["physical_standstill_verified"])
                self.assertEqual(core.state, ControlState.PAUSED)
                self.assertFalse(core.stop_unconfirmed)
                self.assertIsNone(core.fault_reason)

                # Only an explicit subsequent arm() enters ARMED.
                clk.advance(0.01)
                self._seed_fresh(clk, backend, arm_mb, touch_mb)
                core.arm()
                self.assertEqual(core.state, ControlState.ARMED)
                core.request_pause("clean_shutdown")
                self.assertEqual(core.state, ControlState.PAUSED)
                self.assertFalse(core.stop_unconfirmed)

    def test_gripper_stop_exception_latches_unconfirmed_and_blocks_clear_fault(self) -> None:
        """R1: gripper request_stop exception during pause also latches FAULT + stop_unconfirmed."""
        clk = _FakeClock()
        fail_gripper = {"fail": True}

        class _FlakyGripperPort:
            def latest_snapshot(self):
                return None

            def submit_target(self, position: int, speed=None, force=None) -> None:
                pass

            def request_stop(self) -> None:
                if fail_gripper["fail"]:
                    raise RuntimeError("injected gripper request_stop failure")

            def check_health(self) -> str | None:
                return None

            def clear_error(self) -> None:
                pass

        cfg = ControlConfig(rate_hz=125.0, gripper_enabled=False, recording_enabled=False)
        backend = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0)
        arm_mb = LatestMailbox("arm_gstop", clock_monotonic=clk.monotonic, clock_wall=clk.time)
        touch_mb = LatestMailbox("touch_gstop", clock_monotonic=clk.monotonic, clock_wall=clk.time)
        core = TeleopControlCore(
            control_config=cfg,
            mapping_config=MappingConfig(),
            kinematics=UR3Kinematics(),
            arm_backend=backend,
            arm_mailbox=arm_mb,
            touch_mailbox=touch_mb,
            gripper_port=_FlakyGripperPort(),
            clock_monotonic=clk.monotonic,
            clock_wall=clk.time,
            sleep_fn=clk.sleep,
        )
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()
        self.assertTrue(core.step_once().committed)
        core.request_pause("pause_with_gripper_stop_err")
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertTrue(core.stop_unconfirmed)
        with self.assertRaises(RuntimeError):
            core.clear_fault()
        fail_gripper["fail"] = False
        clk.advance(0.01)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.confirm_stop_and_clear_fault(physical_standstill_verified=True)
        self.assertEqual(core.state, ControlState.PAUSED)
        self.assertFalse(core.stop_unconfirmed)

    def test_ik_worker_join_timeout_retains_handle_blocks_restart_and_recovers(self) -> None:
        """R2: IKGoalWorker stop timeout must retain thread handle, reject restart/clear_error, and preserve single solver."""
        clk = _FakeClock()
        core, backend, arm_mb, touch_mb = self._make_core(clk=clk)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()

        entered = threading.Event()
        release = threading.Event()
        active_lock = threading.Lock()
        active = {"cur": 0, "peak": 0}
        orig_solve = core.kinematics.solve_ik

        def blocked_solve(*args, **kwargs):
            with active_lock:
                active["cur"] += 1
                active["peak"] = max(active["peak"], active["cur"])
                entered.set()
            release.wait(5.0)
            try:
                return orig_solve(*args, **kwargs)
            finally:
                with active_lock:
                    active["cur"] -= 1

        core.kinematics.solve_ik = blocked_solve  # type: ignore[method-assign]
        # Feed a new touch pose so IKGoalWorker invokes solve_ik on its background thread.
        clk.advance(0.01)
        touch_mb.put(
            TouchInput(pose=PoseSE3.from_position_rot((0.01, 0.0, 0.0), np.eye(3), frame_id="/map")),
            source_ts=clk.wall,
            recv_monotonic=clk.mono,
        )
        core.ik_worker.start()
        self.assertTrue(entered.wait(2.0), "Blocked IK solve did not start in time")
        old_thread = core.ik_worker._thread
        self.assertIsNotNone(old_thread)

        with self.assertRaises(TimeoutError):
            core.ik_worker.stop(timeout_s=0.05)

        # Handle retained, error latched, restart & clear_error & core.clear_fault all refused!
        self.assertIs(core.ik_worker._thread, old_thread)
        assert old_thread is not None
        self.assertTrue(old_thread.is_alive())
        self.assertIsNotNone(core.ik_worker.check_health())
        self.assertEqual(core.state, ControlState.FAULT)

        with self.assertRaises(RuntimeError):
            core.ik_worker.start()
        with self.assertRaises(RuntimeError):
            core.ik_worker.clear_error()
        with self.assertRaises(RuntimeError):
            core.clear_fault("must_not_mask_alive_ik_thread")
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertEqual(active["peak"], 1)

        # Release blocked solve -> old thread exits cleanly without looping again.
        release.set()
        old_thread.join(timeout=2.0)
        self.assertFalse(old_thread.is_alive())

        # Finalize stop(), clear_error(), then clean restart succeeds with single solver!
        core.ik_worker.stop(timeout_s=1.0)
        self.assertIsNone(core.ik_worker._thread)
        # Prior shutdown error remains latched until explicitly acknowledged via clear_error().
        with self.assertRaises(RuntimeError):
            core.ik_worker.start()
        core.clear_fault("ik_thread_confirmed_exited")
        self.assertEqual(core.state, ControlState.PAUSED)
        self.assertIsNone(core.ik_worker.check_health())
        core.ik_worker.start()
        self.assertEqual(active["peak"], 1)
        core.ik_worker.stop(timeout_s=1.0)

    def test_ik_worker_overlapping_stop_never_discards_new_generation_handle(self) -> None:
        """R2b: Overlapping IKGoalWorker.stop() calls must never clear T2's handle or spawn a second solver."""
        clk = _FakeClock()
        core, backend, arm_mb, touch_mb = self._make_core(clk=clk)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()

        block_new = {"enabled": False}
        entered = threading.Event()
        release = threading.Event()
        count_lock = threading.Lock()
        counts = {"cur": 0, "peak": 0}
        orig_solve = core.kinematics.solve_ik

        def gated_solve(*args, **kwargs):
            if block_new["enabled"]:
                with count_lock:
                    counts["cur"] += 1
                    counts["peak"] = max(counts["peak"], counts["cur"])
                    entered.set()
                try:
                    if not release.wait(5.0):
                        raise TimeoutError("ik barrier timeout")
                    return orig_solve(*args, **kwargs)
                finally:
                    with count_lock:
                        counts["cur"] -= 1
            return orig_solve(*args, **kwargs)

        core.kinematics.solve_ik = gated_solve  # type: ignore[method-assign]
        core.ik_worker.start()
        t1 = core.ik_worker._thread
        assert t1 is not None
        orig_join = t1.join
        first_join_done = threading.Event()
        allow_first_resume = threading.Event()

        def scheduled_join(timeout=None):
            orig_join(timeout)
            if threading.current_thread().name == "r2b-ik-stop-a":
                first_join_done.set()
                if not allow_first_resume.wait(5.0):
                    raise TimeoutError("ik join barrier timeout")

        t1.join = scheduled_join  # type: ignore[method-assign]
        stop_a_errors: list[Exception] = []

        def run_stop_a() -> None:
            try:
                core.ik_worker.stop(timeout_s=1.0)
            except Exception as exc:
                stop_a_errors.append(exc)

        stopper_a = threading.Thread(target=run_stop_a, name="r2b-ik-stop-a")
        stopper_a.start()
        self.assertTrue(first_join_done.wait(2.0))

        # Stop B finalizes T1; then start() launches T2 with a fresh Touch pose triggering solve_ik.
        core.ik_worker.stop(timeout_s=1.0)
        self.assertIsNone(core.ik_worker._thread)
        block_new["enabled"] = True
        clk.advance(0.01)
        touch_mb.put(
            TouchInput(pose=PoseSE3.from_position_rot((0.01, 0.0, 0.0), np.eye(3), frame_id="/map")),
            source_ts=clk.wall,
            recv_monotonic=clk.mono,
        )
        core.ik_worker.start()
        t2 = core.ik_worker._thread
        t2_stop_ev = core.ik_worker._stop_event
        assert t2 is not None
        self.assertTrue(entered.wait(2.0))

        # Resume stale stop A -> MUST NOT discard T2's handle or clear T2's stop_event!
        allow_first_resume.set()
        stopper_a.join(timeout=2.0)
        self.assertFalse(stopper_a.is_alive())
        self.assertEqual(stop_a_errors, [])
        self.assertTrue(t2.is_alive())
        self.assertIs(core.ik_worker._thread, t2)
        self.assertIs(core.ik_worker._stop_event, t2_stop_ev)
        self.assertFalse(t2_stop_ev.is_set())
        self.assertIsNone(core.ik_worker.check_health())

        # Second start() while T2 runs must be idempotent (NO T3, single solver).
        core.ik_worker.start()
        self.assertIs(core.ik_worker._thread, t2)
        self.assertEqual(counts["peak"], 1)

        release.set()
        core.ik_worker.stop(timeout_s=2.0)
        self.assertFalse(t2.is_alive())
        self.assertIsNone(core.ik_worker._thread)
        self.assertEqual(counts["peak"], 1)

    def test_arm_partial_failure_rolls_back_ik_worker_and_state(self) -> None:
        """Audit P2: If recorder.start_episode() fails mid-arm(), ik_worker must be deactivated and core stay PAUSED."""
        clk = _FakeClock()

        class _FailingRecorder:
            def enqueue_nowait(self, record) -> None:
                pass

            def start_episode(self, metadata) -> int:
                raise OSError("ENOSPC writing episode_meta.json")

            def check_health(self) -> str | None:
                return None

        cfg = ControlConfig(rate_hz=125.0, gripper_enabled=False, recording_enabled=True)
        backend = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1.0, clock_monotonic=clk.monotonic)
        arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox(
            "arm_rb", fault_on_regression=True, clock_monotonic=clk.monotonic, clock_wall=clk.time
        )
        touch_mb: LatestMailbox[TouchInput] = LatestMailbox(
            "touch_rb", fault_on_regression=True, clock_monotonic=clk.monotonic, clock_wall=clk.time
        )
        core = TeleopControlCore(
            control_config=cfg,
            mapping_config=MappingConfig(),
            kinematics=UR3Kinematics(),
            arm_backend=backend,
            arm_mailbox=arm_mb,
            touch_mailbox=touch_mb,
            recorder=_FailingRecorder(),
            clock_monotonic=clk.monotonic,
            clock_wall=clk.time,
            sleep_fn=clk.sleep,
        )
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        with self.assertRaises(OSError):
            core.arm()
        self.assertEqual(core.state, ControlState.PAUSED)
        self.assertFalse(core.ik_worker._active)
        self.assertIsNone(core._planner)

    def test_confirm_stop_recovery_handles_latched_arm_mailbox_only_with_post_fault_sample(self) -> None:
        """Audit P2: arm_mailbox latched error + stop_unconfirmed requires a brand-new post-fault stationary sample."""
        clk = _FakeClock()
        core, backend, arm_mb, touch_mb = self._make_core(clk=clk)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        core.arm()
        self.assertTrue(core.step_once().committed)

        # Make stop_servo fail AND inject regressive arm timestamp to latch both arm_mailbox error + stop_unconfirmed!
        stop_fail = {"fail": True}
        backend.stop_servo = lambda: (not stop_fail["fail"])  # type: ignore[method-assign]
        clk.advance(0.008)
        arm_mb.put(backend.read_feedback(), source_ts=clk.wall - 0.5, recv_monotonic=clk.mono)
        self.assertIsNotNone(arm_mb.latched_error)
        rep = core.step_once()
        self.assertFalse(rep.committed)
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertTrue(core.stop_unconfirmed)

        # Restore stop_servo -> True, but WITHOUT any new sample arriving after fault -> MUST STILL REFUSE!
        stop_fail["fail"] = False
        with self.assertRaises(RuntimeError):
            core.confirm_stop_and_clear_fault(physical_standstill_verified=True)
        self.assertEqual(core.state, ControlState.FAULT)
        self.assertTrue(core.stop_unconfirmed)

        # Now deliver a brand-new valid stationary sample strictly AFTER the fault -> recovery succeeds to PAUSED!
        clk.advance(0.01)
        backend.set_actual_state(backend.read_feedback().q, qd=(0.0,) * 6)
        self._seed_fresh(clk, backend, arm_mb, touch_mb)
        receipt = core.confirm_stop_and_clear_fault(physical_standstill_verified=True)
        self.assertEqual(receipt["state"], "PAUSED")
        self.assertEqual(core.state, ControlState.PAUSED)
        self.assertFalse(core.stop_unconfirmed)
        self.assertIsNone(arm_mb.latched_error)

    def test_r4_02_atomic_recovery_check_clear_race_and_repeated_fault_watermarks(self) -> None:
        """R4-02: Concurrent new fault after recovery snapshot (via latch_error or put) must NOT be erased;
        repeated faults must advance error_gen/watermark so pre-latest-fault samples are rejected."""
        # Case 1 & 2: Deterministic Event-barrier interleaving for BOTH latch_error() and put() internal regression!
        for inject_mode in ("latch_error", "put_regressive", "put_future"):
            with self.subTest(inject_mode=inject_mode):
                clk = _FakeClock()
                core, backend, arm_mb, touch_mb = self._make_core(clk=clk)
                self._seed_fresh(clk, backend, arm_mb, touch_mb)
                core.arm()
                self.assertTrue(core.step_once().committed)

                backend.stop_servo = lambda: False  # type: ignore[method-assign]
                core.request_pause("failed_stop")
                self.assertTrue(core.stop_unconfirmed)
                backend.stop_servo = lambda: True  # type: ignore[method-assign]

                checked = threading.Event()
                injected = threading.Event()
                orig_get = arm_mb.get_fresh_for_recovery

                def paused_get(*args, **kwargs):
                    env = orig_get(*args, **kwargs)
                    checked.set()
                    self.assertTrue(injected.wait(2.0))
                    return env

                arm_mb.get_fresh_for_recovery = paused_get  # type: ignore[method-assign]

                def inject_concurrent_error() -> None:
                    self.assertTrue(checked.wait(2.0))
                    clk.advance(0.001)
                    if inject_mode == "latch_error":
                        arm_mb.latch_error("new feedback parse error AFTER recovery snapshot")
                    elif inject_mode == "put_regressive":
                        arm_mb.put(backend.read_feedback(), source_ts=clk.wall - 0.5, recv_monotonic=clk.mono)
                    else:
                        arm_mb.put(backend.read_feedback(), source_ts=clk.wall + 2.0, recv_monotonic=clk.mono)
                    injected.set()

                producer = threading.Thread(target=inject_concurrent_error)
                producer.start()
                with self.assertRaises(RuntimeError):
                    core.confirm_stop_and_clear_fault(physical_standstill_verified=True)
                producer.join(timeout=2.0)
                self.assertFalse(producer.is_alive())
                arm_mb.get_fresh_for_recovery = orig_get  # type: ignore[method-assign]

                # New error MUST be preserved, core stays FAULT, and re-arming with pre-error sample is refused!
                self.assertIsNotNone(arm_mb.latched_error)
                self.assertEqual(core.state, ControlState.FAULT)
                self.assertTrue(core.stop_unconfirmed)
                with self.assertRaises(RuntimeError):
                    core.arm()

                # Without a new sample AFTER the concurrent error, recovery still refuses!
                with self.assertRaises(RuntimeError):
                    core.confirm_stop_and_clear_fault(physical_standstill_verified=True)

                # Only after a brand-new valid stationary sample arrives strictly AFTER the new error does recovery pass!
                clk.advance(0.005)
                backend.set_actual_state(backend.read_feedback().q, qd=(0.0,) * 6)
                self._seed_fresh(clk, backend, arm_mb, touch_mb)
                receipt = core.confirm_stop_and_clear_fault(physical_standstill_verified=True)
                self.assertEqual(receipt["state"], "PAUSED")
                self.assertEqual(core.state, ControlState.PAUSED)
                self.assertIsNone(arm_mb.latched_error)

        # Case 3: Repeated faults (Error A -> valid sample S1 -> Error B via latch_error AND put() regression):
        # S1 MUST be rejected because it arrived before Error B!
        clk = _FakeClock()
        arm_mb = LatestMailbox(
            "arm_rep", fault_on_regression=True, clock_monotonic=clk.monotonic, clock_wall=clk.time
        )
        fb = ArmFeedback(q=NOMINAL_DEMO_JOINTS_RAD, qd=(0.0,) * 6)
        arm_mb.put(fb, source_ts=clk.wall, recv_monotonic=clk.mono, seq=1)

        clk.advance(0.001)
        arm_mb.latch_error("first parse failure")
        gen1 = arm_mb.error_gen
        clk.advance(0.001)
        arm_mb.put(fb, source_ts=clk.wall, recv_monotonic=clk.mono, seq=2)
        self.assertEqual(arm_mb.get_fresh_for_recovery().seq, 2)

        # Second error via latch_error() advances error_gen & watermark -> sample seq=2 is now rejected!
        clk.advance(0.001)
        arm_mb.latch_error("second parse failure")
        self.assertGreater(arm_mb.error_gen, gen1)
        self.assertEqual(arm_mb.latched_error, "first parse failure")  # preserves first root cause
        with self.assertRaises(MailboxError):
            arm_mb.get_fresh_for_recovery()

        # New sample seq=3 accepted after second error; then third error via put() internal regression!
        clk.advance(0.001)
        arm_mb.put(fb, source_ts=clk.wall, recv_monotonic=clk.mono, seq=3)
        self.assertEqual(arm_mb.get_fresh_for_recovery().seq, 3)
        gen2 = arm_mb.error_gen

        clk.advance(0.001)
        out_reg = arm_mb.put(fb, source_ts=clk.wall - 0.2, recv_monotonic=clk.mono, seq=4)
        self.assertEqual(out_reg.status, PutStatus.REJECTED_REGRESSIVE)
        self.assertGreater(arm_mb.error_gen, gen2)
        with self.assertRaises(MailboxError):
            arm_mb.get_fresh_for_recovery()

        # Stale clear_error_if_gen(gen2) returns False and preserves latched error; current gen succeeds after new sample.
        self.assertFalse(arm_mb.clear_error_if_gen(gen2))
        self.assertIsNotNone(arm_mb.latched_error)
        clk.advance(0.001)
        arm_mb.put(fb, source_ts=clk.wall, recv_monotonic=clk.mono, seq=4)
        self.assertEqual(arm_mb.get_fresh_for_recovery().seq, 4)
        self.assertTrue(arm_mb.clear_error_if_gen(arm_mb.error_gen))
        self.assertIsNone(arm_mb.latched_error)

    def test_responsive_1rad_s_limit_and_boundary_hold_zero_rubber_band(self) -> None:
        # 1.50 rad/s safety envelope validates; > 1.50 rad/s is rejected.
        fast_cfg = ControlConfig(
            rate_hz=125.0,
            ik_rate_hz=125.0,
            max_velocity_rad_s=1.5,
            max_acceleration_rad_s2=12.0,
            max_jerk_rad_s3=120.0,
            gripper_enabled=False,
            recording_enabled=False,
            hold_on_ik_reject=True,
        )
        fast_cfg.validate()
        with self.assertRaises(ValueError):
            ControlConfig(max_velocity_rad_s=1.55).validate()

        clk = _FakeClock()
        core, backend, arm_mb, touch_mb = self._make_core(clk=clk, control_cfg=fast_cfg)
        self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(0.0, 0.0, 0.0))
        core.arm()

        # Push Touch far outside UR3 reach (+2.0 m -> +1.0 m scaled) so IK enters soft HOLD.
        clk.advance(0.008)
        self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(2.0, 0.0, 0.0))
        self.assertTrue(core.ik_worker.step_once())
        g_hold = core.goal_mailbox.peek()
        assert g_hold is not None and g_hold.value.ik_result is not None
        self.assertFalse(g_hold.value.ik_result.converged)
        self.assertEqual(g_hold.value.target_q, NOMINAL_DEMO_JOINTS_RAD)

        # Pull Touch 4 mm back inward from (2.000 -> 1.996): sliding re-anchor means immediate
        # smooth inward response from current robot pose with ZERO rubber-band dead-zone or jump!
        clk.advance(0.008)
        self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(1.996, 0.0, 0.0))
        self.assertTrue(core.ik_worker.step_once())
        g_return = core.goal_mailbox.peek()
        assert g_return is not None and g_return.value.ik_result is not None
        self.assertTrue(g_return.value.ik_result.converged)
        max_jump = max(abs(a - b) for a, b in zip(g_return.value.target_q, NOMINAL_DEMO_JOINTS_RAD))
        self.assertGreater(max_jump, 1e-4)
        self.assertLess(max_jump, 0.05)

    def test_move_to_ready_pose_smooth_bounded_and_interruptible(self) -> None:
        from teleop_v2.runner import DEFAULT_READY_JOINTS_DEG, move_to_ready_pose, parse_ready_joints_deg

        target_q = parse_ready_joints_deg("67.6,-93.9,82.9,-79.1,-89.9,-22.1")
        self.assertEqual(len(target_q), 6)
        with self.assertRaises(ValueError):
            parse_ready_joints_deg("1,2,3")

        clk = _FakeClock()
        q0 = tuple(math.radians(v) for v in (0.0, -90.0, 0.0, -90.0, 0.0, 0.0))
        arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox(
            "ready_arm", fault_on_regression=True, clock_monotonic=clk.monotonic, clock_wall=clk.time
        )
        kin = UR3Kinematics()
        live_backend = FakeArmBackend(q0, follow_alpha=1.0, clock_monotonic=clk.monotonic)
        arm_mb.put(ArmFeedback(q=live_backend.q, qd=(0.0,) * 6, speed_scaling=1.0), source_ts=clk.wall, recv_monotonic=clk.mono)

        def _sleep(dt: float) -> None:
            clk.sleep(dt)
            arm_mb.put(ArmFeedback(q=live_backend.q, qd=(0.0,) * 6, speed_scaling=1.0), source_ts=clk.wall, recv_monotonic=clk.mono)

        reached, reason = move_to_ready_pose(
            arm_backend=live_backend,
            arm_mailbox=arm_mb,
            kinematics=kin,
            target_q_rad=target_q,
            max_velocity_rad_s=0.35,
            clock_monotonic=clk.monotonic,
            sleep_fn=_sleep,
        )
        self.assertTrue(reached, reason)
        self.assertEqual(live_backend.stop_count, 1)
        self.assertLess(max(abs(a - b) for a, b in zip(live_backend.q, target_q)), 0.01)

        # Verify early abort stops immediately and calls stop_servo().
        live_backend2 = FakeArmBackend(q0, follow_alpha=1.0, clock_monotonic=clk.monotonic)
        arm_mb2: LatestMailbox[ArmFeedback] = LatestMailbox(
            "ready_arm2", fault_on_regression=True, clock_monotonic=clk.monotonic, clock_wall=clk.time
        )
        arm_mb2.put(ArmFeedback(q=live_backend2.q, qd=(0.0,) * 6, speed_scaling=1.0), source_ts=clk.wall, recv_monotonic=clk.mono)
        ticks = {"n": 0}
        def _abort_after_5() -> str | None:
            ticks["n"] += 1
            return "operator_key" if ticks["n"] > 5 else None
        reached2, reason2 = move_to_ready_pose(
            arm_backend=live_backend2,
            arm_mailbox=arm_mb2,
            kinematics=kin,
            target_q_rad=parse_ready_joints_deg(DEFAULT_READY_JOINTS_DEG),
            max_velocity_rad_s=0.35,
            abort_check=_abort_after_5,
            clock_monotonic=clk.monotonic,
            sleep_fn=lambda dt: (clk.sleep(dt), arm_mb2.put(ArmFeedback(q=live_backend2.q, qd=(0.0,) * 6, speed_scaling=1.0), source_ts=clk.wall, recv_monotonic=clk.mono)),
        )
        self.assertFalse(reached2)
        self.assertIn("aborted", reason2)
        self.assertEqual(live_backend2.stop_count, 1)

    def test_boundary_tangential_xy_sliding_glides_instead_of_freezing(self) -> None:
        clk = _FakeClock()
        kin = UR3Kinematics()
        q_ready = tuple(math.radians(v) for v in (67.6, -94.0, 104.6, -100.7, -89.9, -22.1))
        r_down = kin.fk(q_ready, include_tcp=True).rotation_matrix
        # Walk to outer -Y boundary at Z=+140mm where pushing further -Y fails IK.
        q_edge = q_ready
        for i in range(60):
            p_try = (0.0, -0.30 - 0.005 * (i + 1), 0.14)
            res = kin.solve_ik(
                PoseSE3.from_position_rot(p_try, r_down, frame_id="base"),
                q_edge,
                max_iters=25,
                include_tcp=True,
            )
            if res.converged and res.q is not None:
                q_edge = res.q
            else:
                break
        p_start = kin.fk(q_edge, include_tcp=True).position_m

        cfg = ControlConfig(
            rate_hz=125.0,
            ik_rate_hz=125.0,
            max_velocity_rad_s=1.4,
            max_acceleration_rad_s2=20.0,
            max_jerk_rad_s3=250.0,
            ik_max_iters=25,
            gripper_enabled=False,
            recording_enabled=False,
            hold_on_ik_reject=True,
        )
        mcfg = MappingConfig(
            target_mode="pose_6d",
            ballistic_scaling=True,
            min_position_scale=0.6,
            max_position_scale=2.5,
            ballistic_low_speed_m_s=0.025,
            ballistic_high_speed_m_s=0.14,
            ballistic_z_linear_scale=1.5,
        )
        backend = FakeArmBackend(q_edge, follow_alpha=1.0, clock_monotonic=clk.monotonic)
        arm_mb: LatestMailbox[ArmFeedback] = LatestMailbox(
            "arm_slide", fault_on_regression=True, clock_monotonic=clk.monotonic, clock_wall=clk.time
        )
        touch_mb: LatestMailbox[TouchInput] = LatestMailbox(
            "touch_slide", fault_on_regression=True, clock_monotonic=clk.monotonic, clock_wall=clk.time
        )
        core = TeleopControlCore(
            control_config=cfg,
            mapping_config=mcfg,
            kinematics=kin,
            arm_backend=backend,
            arm_mailbox=arm_mb,
            touch_mailbox=touch_mb,
            clock_monotonic=clk.monotonic,
            clock_wall=clk.time,
            sleep_fn=clk.sleep,
        )
        self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(0.0, 0.0, 0.0))
        core.arm()

        # Sweep Touch diagonally outward (-Y) AND sideways (+X) for 15 steps along the reach edge:
        # tangential sliding must glide +X cleanly instead of swallowing the sweep in HOLD!
        tx, ty = 0.0, 0.0
        converged_count = 0
        for _ in range(15):
            clk.advance(0.016)
            tx += 0.008
            ty -= 0.004
            self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(tx, ty, 0.0))
            self.assertTrue(core.ik_worker.step_once())
            g = core.goal_mailbox.peek()
            assert g is not None and g.value.ik_result is not None
            if g.value.ik_result.converged:
                converged_count += 1
        g_end = core.goal_mailbox.peek()
        assert g_end is not None and g_end.value.target_pose is not None
        p_end = g_end.value.target_pose.position_m
        self.assertEqual(converged_count, 15)
        self.assertGreater(p_end[0] - p_start[0], 0.08)  # glided > 80 mm sideways along boundary!
        self.assertAlmostEqual(p_end[2], p_start[2], delta=0.005)

        # Pulling inward (+Y) responds immediately on the very next frame with zero deadband.
        clk.advance(0.016)
        ty += 0.010
        self._seed_fresh(clk, backend, arm_mb, touch_mb, pos=(tx, ty, 0.0))
        self.assertTrue(core.ik_worker.step_once())
        g_in = core.goal_mailbox.peek()
        assert g_in is not None and g_in.value.ik_result is not None and g_in.value.target_pose is not None
        self.assertTrue(g_in.value.ik_result.converged)
        self.assertGreater(g_in.value.target_pose.position_m[1], p_end[1] + 0.002)


if __name__ == "__main__":
    unittest.main()
