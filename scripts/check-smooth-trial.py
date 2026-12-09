"""Offline regression tests for the independent experiment. Robot APIs mocked."""
import importlib.util
import math
from pathlib import Path
import socket
import sys
import tempfile
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import teleop_smooth_trial as trial


class TrajectoryTests(unittest.TestCase):
    def test_all_six_retarget_reverse_and_dynamic_bounds(self):
        p=trial.Parameters()
        plan=trial.SmoothPlanner([0.]*6,p)
        old_a=[0.]*6
        old_q=[0.]*6
        for i in range(1500):
            sign=1 if (i//173)%2==0 else -1
            goal=[sign*(.04+.015*j) for j in range(6)]
            q,v,a=plan.step(goal)
            self.assertTrue(all(abs(x)<=p.max_velocity+1e-8 for x in v))
            self.assertTrue(all(abs(x)<=p.max_acceleration+1e-8 for x in a))
            self.assertTrue(all(abs(x-y)<=p.max_jerk*p.period+1e-8 for x,y in zip(a,old_a)))
            self.assertTrue(all(abs(x-y)<=p.max_velocity*p.period+1e-8 for x,y in zip(q,old_q)))
            old_q,old_a=q,a

    def test_settles_and_does_not_jump_to_first_target(self):
        p=trial.Parameters()
        initial=[1.,-2.,.5,-1.,-.4,-6.2]
        plan=trial.SmoothPlanner(initial,p)
        target=[v+.1 for v in initial]
        first=plan.step(target)[0]
        self.assertLess(max(abs(x-y) for x,y in zip(first,initial)),1e-6)
        for _ in range(600): q,v,a=plan.step(target)
        for x,y in zip(q,target): self.assertAlmostEqual(x,y,places=8)
        self.assertLess(max(map(abs,v)),1e-8)
        self.assertLess(max(map(abs,a)),1e-8)

    def test_lower_speed_scaling_slows_progress_and_zero_rejects(self):
        p=trial.Parameters()
        slow,normal=trial.SmoothPlanner([0.]*6,p),trial.SmoothPlanner([0.]*6,p)
        for _ in range(50):
            a=slow.step([.5]*6,.25)[0]
            b=normal.step([.5]*6,1.)[0]
        self.assertLess(a[0],b[0])
        for invalid in (0.,-1.,float('nan'),2.):
            with self.assertRaises(ValueError): slow.step([0.]*6,invalid)

    def test_invalid_samples_and_preserved_trial_envelope(self):
        for kwargs in (dict(rate_hz=0),dict(rate_hz=126),dict(gain=99),dict(lookahead_s=.3),
                       dict(max_velocity=.2),dict(max_acceleration=float('nan')),dict(duration_s=31)):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                trial.Parameters(**kwargs).validate()
        for v in ([0.]*5,[float('nan')]*6,[float('inf')]*6):
            with self.assertRaises(ValueError): trial.six(v)

    def test_continuous_touch_unwrap_both_directions(self):
        for sign in (-1,1):
            mapping=trial.RelativeTouch([0.]*6,[0.]*6,1.)
            for i in range(1,701):
                angle=sign*i*.01
                got=mapping.update([math.atan2(math.sin(angle),math.cos(angle))]*6)
                for x in got: self.assertAlmostEqual(x,angle,places=8)


class IsolationTests(unittest.TestCase):
    def test_offline_works_with_all_socket_access_prohibited(self):
        with tempfile.TemporaryDirectory() as folder:
            def forbid(*a,**k): raise AssertionError('Offline tried to access a socket')
            with patch.object(socket,'socket',side_effect=forbid),patch.object(socket,'create_connection',side_effect=forbid):
                report=trial.offline(trial.Parameters(duration_s=1.),Path(folder))
            self.assertEqual(report['robot_connections_opened'],0)
            self.assertTrue(report['generator_limits_verified'])

    def test_used_sample_staleness_even_if_a_newer_cache_exists(self):
        sample=([0.]*6,10.,100.,[0.]*6)
        trial.check_fresh_samples((sample,),trial.Parameters(),now=10.1,wall=100.1)
        with self.assertRaises(RuntimeError):
            trial.check_fresh_samples((sample,),trial.Parameters(),now=10.31,wall=100.31)
        with self.assertRaises(RuntimeError):
            trial.check_fresh_samples((sample,),trial.Parameters(),now=9.,wall=99.)

    def test_pacer_waits_no_catchup_and_rejects_long_stall(self):
        class Clock:
            now=1.
            def time(self): return self.now
            def sleep(self,t): self.now+=t
        c=Clock()
        with patch.object(trial.time,'monotonic',c.time),patch.object(trial.time,'sleep',c.sleep):
            pacer=trial.Pacer(trial.Parameters())
            self.assertEqual(pacer.wait(),1.)
            self.assertAlmostEqual(pacer.wait(),1.008)
            c.now+=.01
            self.assertAlmostEqual(pacer.wait(),1.018)
            self.assertAlmostEqual(pacer.wait(),1.026)
            c.now+=.1
            with self.assertRaises(TimeoutError): pacer.wait()


class RtdeAdapterTests(unittest.TestCase):
    def setup_adapter(self,failure=None,watchdog=True):
        events=[]
        class Control:
            FLAG_UPLOAD_SCRIPT=1
            FLAG_NO_WAIT=16
            def __init__(self,*a): events.append(('construct_control',a))
            def isProgramRunning(self): return True
            def setWatchdog(self,hz): events.append(('watchdog',hz));return watchdog
            def servoJ(self,*args):
                events.append(('servoJ',args))
                if isinstance(failure,Exception): raise failure
                return failure is not False
            def kickWatchdog(self): events.append(('kick',));return True
            def servoStop(self,a): events.append(('servoStop',a));return True
            def stopScript(self): events.append(('stopScript',))
            def disconnect(self): events.append(('disconnect_control',))
        class Receive:
            def __init__(self,*args): events.append(('construct_receive',args))
            def getTimestamp(self): return 1.
            def getActualQ(self): return [0.]*6
            def getActualQd(self): return [0.]*6
            def getSpeedScaling(self): return .5
            def getTargetSpeedFraction(self): return .5
            def disconnect(self): events.append(('disconnect_receive',))
        patches=patch.dict(sys.modules,{'rtde_control':NS(RTDEControlInterface=Control),
                                       'rtde_receive':NS(RTDEReceiveInterface=Receive)})
        return events,patches

    def test_construct_no_home_no_initial_servo_and_correct_parameters(self):
        events,modules=self.setup_adapter()
        with modules:
            adapter=trial.RtdeServo('MOCK',trial.Parameters())
            self.assertFalse(any(e[0]=='servoJ' for e in events))
            self.assertEqual(adapter.state()[2],.25)
            adapter.send([0.]*6)
            adapter.close()
        sent=next(e[1] for e in events if e[0]=='servoJ')
        self.assertEqual(sent[3:],(.008,.2,150))
        self.assertFalse(any(e[0]=='kick' for e in events))
        self.assertEqual(sum(e[0]=='servoStop' for e in events),1)
        self.assertEqual(sum(e[0]=='construct_control' for e in events),1)

    def test_ambiguous_or_false_send_still_requests_stop_without_retry(self):
        for failure in (False,ConnectionError('ambiguous submission')):
            events,modules=self.setup_adapter(failure=failure)
            with modules:
                adapter=trial.RtdeServo('MOCK',trial.Parameters())
                with self.assertRaises((RuntimeError,ConnectionError)):
                    adapter.send([0.]*6)
                adapter.close()
            self.assertEqual(sum(e[0]=='servoJ' for e in events),1)
            self.assertEqual(sum(e[0]=='servoStop' for e in events),1)
            self.assertEqual(sum(e[0]=='construct_control' for e in events),1)

    def test_watchdog_rejection_never_sends_target(self):
        events,modules=self.setup_adapter(watchdog=False)
        with modules,self.assertRaises(RuntimeError):
            trial.RtdeServo('MOCK',trial.Parameters())
        self.assertFalse(any(e[0]=='servoJ' for e in events))
        self.assertEqual(sum(e[0]=='stopScript' for e in events),1)

    def test_rtde_timestamp_stall_and_program_stop_reject(self):
        events,modules=self.setup_adapter()
        with modules:
            adapter=trial.RtdeServo('MOCK',trial.Parameters())
            adapter.state()
            adapter.stamp_at=time_value=trial.time.monotonic()-1.
            with self.assertRaises(RuntimeError): adapter.state()
            adapter.close()


if __name__=='__main__':
    unittest.main()
