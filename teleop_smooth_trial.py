#!/usr/bin/env python3
"""Independent CB3 smooth-control experiment. Default: offline, no device access.

offline: synthetic or saved targets -> jerk-limited 125 Hz candidate CSV.
shadow: live ROS input -> candidate CSV only; never opens a robot connection.
hardware: explicit operator r + Enter -> a bounded arm-only RTDE servo trial.

Original teleop_unified.py, teach_guard.py, launchers and data are not changed.
"""
import argparse
from dataclasses import asdict, dataclass
from datetime import datetime
import hashlib
from importlib.metadata import version
import json
import math
from pathlib import Path
import queue
import select
import socket
import sys
import threading
import time

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from sim.mapping import map_touch, UR_NAMES


@dataclass(frozen=True)
class Parameters:
    rate_hz: float = 125.
    record_hz: float = 10.
    lookahead_s: float = .2
    gain: int = 150
    max_velocity: float = .1
    max_acceleration: float = .3
    max_jerk: float = 1.
    touch_scale: float = 1.
    duration_s: float = 10.
    # Preserved commissioning checks from the original guarded path.
    stale_s: float = .30
    tracking_gap_rad: float = .08
    # New trial diagnostics: missed two cycles -> end, no burst catch-up.
    max_lateness_s: float = .016
    watchdog_hz: float = 20.

    @property
    def period(self):
        return 1. / self.rate_hz

    def validate(self):
        values = asdict(self)
        if not all(math.isfinite(v) and v > 0 for v in values.values()):
            raise ValueError('Every parameter must be finite and positive')
        if self.rate_hz > 125 or self.record_hz > self.rate_hz:
            raise ValueError('CB3 experiment: rate <=125 Hz, record rate <= control rate')
        if not .03 <= self.lookahead_s <= .2 or not 100 <= self.gain <= 2000:
            raise ValueError('CB3 servoj: lookahead 0.03..0.2 s; gain 100..2000')
        if self.max_velocity > .1 or self.touch_scale > 1 or self.duration_s > 30:
            raise ValueError('Preserve trial envelope: target speed <=0.1 rad/s, gain <=1, duration <=30 s')


def six(values):
    result = tuple(float(v) for v in values)
    if len(result) != 6 or not all(math.isfinite(v) for v in result):
        raise ValueError('Expected six finite joint values')
    return result


def check_fresh_samples(samples, parameters, now=None, wall=None):
    now = time.monotonic() if now is None else now
    wall = time.time() if wall is None else wall
    if any(not 0 <= now-s[1] < parameters.stale_s or not 0 <= wall-s[2] < parameters.stale_s
           for s in samples):
        raise RuntimeError('The Touch/actual samples USED for this target became stale')


class SmoothPlanner:
    """Ruckig position OTG; retains planned velocity/acceleration at retargeting.

    Limits concern the generated trajectory, not certified physical speed limits.
    It does not calculate IK or perform collision checking.
    """
    def __init__(self, actual, parameters):
        import ruckig
        parameters.validate()
        self.library, self.parameters = ruckig, parameters
        self.generator = ruckig.Ruckig(6, parameters.period)
        self.input = ruckig.InputParameter(6)
        self.output = ruckig.OutputParameter(6)
        self.input.current_position = list(six(actual))
        self.input.current_velocity = [0.]*6
        self.input.current_acceleration = [0.]*6
        self.input.target_velocity = [0.]*6
        self.input.target_acceleration = [0.]*6
        self.input.max_velocity = [parameters.max_velocity]*6
        self.input.max_acceleration = [parameters.max_acceleration]*6
        self.input.max_jerk = [parameters.max_jerk]*6
        self.position = tuple(actual)

    def step(self, target, speed_scaling=1.):
        if not math.isfinite(speed_scaling) or not 0 < speed_scaling <= 1:
            raise ValueError('Zero/invalid speed scaling: end trial; no automatic resume')
        # Slow the trajectory clock with the controller instead of sending an
        # ever-advancing sequence while the controller is slowed down.
        self.generator.delta_time = self.parameters.period * speed_scaling
        self.input.target_position = list(six(target))
        result = self.generator.update(self.input, self.output)
        if result not in (self.library.Result.Working, self.library.Result.Finished):
            raise RuntimeError(f'Trajectory generator rejected input: {result}')
        q, v, a = map(six, (self.output.new_position, self.output.new_velocity, self.output.new_acceleration))
        self.output.pass_to_input(self.input)
        self.position = q
        return q, v, a


class RelativeTouch:
    def __init__(self, touch, actual, scale):
        self.previous = six(touch)
        self.actual, self.scale = six(actual), scale
        self.delta = [0.]*6

    def update(self, touch):
        touch = six(touch)
        self.delta = [d+math.atan2(math.sin(q-p), math.cos(q-p))
                      for d, q, p in zip(self.delta, touch, self.previous)]
        self.previous = touch
        return tuple(q+self.scale*d for q, d in zip(self.actual, self.delta))


class Pacer:
    """No catch-up sends: each cycle starts at least one nominal period later."""
    def __init__(self, parameters):
        self.parameters = parameters
        self.previous = None

    def wait(self):
        now = time.monotonic()
        if self.previous is not None:
            due = self.previous + self.parameters.period
            if now < due:
                time.sleep(due-now)
            now = time.monotonic()
            if now-due > self.parameters.max_lateness_s:
                raise TimeoutError('Control deadline missed; no catch-up or automatic retry')
        self.previous = now
        return now


class AsyncCsv:
    """Disk I/O is outside the servo loop; overflow/failure ends the trial."""
    def __init__(self, path):
        import csv
        self.queue = queue.Queue(maxsize=1024)
        self.error = None
        self.stream = path.open('x', newline='')
        self.writer = csv.writer(self.stream)
        self.writer.writerow(['unix_s', 'monotonic_s', 'trajectory_step_s']
                             + [f'{prefix}_{name}' for prefix in ('goal_rad', 'candidate_rad',
                                'planned_velocity_rad_s', 'planned_acceleration_rad_s2', 'actual_rad')
                                for name in UR_NAMES])
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        try:
            while True:
                row = self.queue.get()
                if row is None:
                    break
                self.writer.writerow(row)
        except BaseException as exc:
            self.error = exc

    def put(self, row):
        if self.error is not None:
            raise RuntimeError(f'Recording failed: {self.error}')
        self.queue.put_nowait(row)

    def close(self):
        if self.thread.is_alive():
            self.queue.put(None, timeout=2.)
        self.thread.join(timeout=3.)
        if self.thread.is_alive():
            raise RuntimeError('Recording worker did not finish')
        self.stream.close()
        if self.error is not None:
            raise RuntimeError(f'Recording failed: {self.error}')


class RosInputs:
    """Only subscriptions, on a dedicated executor thread. No robot SDK."""
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        self.rclpy, self.lock = rclpy, threading.Lock()
        self.touch = self.actual = None
        self.error = None
        rclpy.init()
        self.node = rclpy.create_node('ur3_smooth_trial_inputs')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions = [
            self.node.create_subscription(JointState, '/phantom/phantom/joint_states', self.on_touch, qos),
            self.node.create_subscription(JointState, '/ur3/actual_joint_states', self.on_actual, qos)]
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        try:
            self.executor.spin()
        except Exception as exc:
            with self.lock:
                self.error = f'ROS receiver ended: {exc}'

    def accept(self, slot, msg, q, velocity=None):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if not math.isfinite(stamp) or not 0 <= time.time()-stamp < .30:
            raise ValueError(f'{slot} sample missing a fresh source timestamp')
        data = (six(q), time.monotonic(), stamp, None if velocity is None else six(velocity))
        with self.lock:
            previous = getattr(self, slot)
            if previous is not None and stamp <= previous[2]:
                return  # Do not refresh stale/duplicate data.
            setattr(self, slot, data)

    def on_touch(self, msg):
        try:
            self.accept('touch', msg, map_touch(msg.position, msg.name))
        except (ValueError, KeyError) as exc:
            with self.lock:
                self.error = str(exc)

    def on_actual(self, msg):
        try:
            if len(msg.name) != 6 or set(msg.name) != set(UR_NAMES) or len(msg.position) != 6 or len(msg.velocity) != 6:
                raise ValueError('Actual feedback needs six unique UR names, positions and velocities')
            order = [msg.name.index(n) for n in UR_NAMES]
            self.accept('actual', msg, [msg.position[i] for i in order], [msg.velocity[i] for i in order])
        except (ValueError, KeyError) as exc:
            with self.lock:
                self.error = str(exc)

    def snapshot(self, parameters):
        with self.lock:
            if self.error:
                raise RuntimeError(self.error)
            touch, actual = self.touch, self.actual
        if touch is None or actual is None:
            raise RuntimeError('Waiting for fresh Touch and actual UR3 joint feedback')
        check_fresh_samples((touch, actual), parameters)
        return touch, actual

    def close(self):
        self.executor.shutdown(timeout_sec=2.)
        self.thread.join(timeout=2.)
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()


def dashboard_preflight(host):
    # Read-only questions, never power/brake/activation/unlock/load/play commands.
    with socket.create_connection((host, 29999), timeout=2.) as sock:
        sock.settimeout(2.)
        with sock.makefile('rwb', buffering=0) as stream:
            stream.readline(4096)
            answers = {}
            for question in ('PolyscopeVersion', 'robotmode', 'safetymode', 'running'):
                stream.write((question+'\n').encode('ascii'))
                answers[question] = stream.readline(4096).decode().strip()
    if '3.15.' not in answers['PolyscopeVersion']:
        raise RuntimeError('This trial targets the observed CB3 PolyScope 3.15 controller')
    if answers['robotmode'] != 'Robotmode: RUNNING' or answers['safetymode'] != 'Safetymode: NORMAL':
        raise RuntimeError(f'Controller not ready: {answers}')
    if answers['running'].lower() != 'program running: false':
        raise RuntimeError('A robot program is already running; do not start a second controller')
    return answers


class RtdeServo:
    """Deferred vendor-library adapter. Construction uploads a controller script.

    Only constructed by explicit hardware mode after the operator types r.
    No homing, gripper calls, automatic reconnection or motion replay.
    """
    def __init__(self, host, parameters):
        import rtde_control
        import rtde_receive
        self.parameters, self.control, self.receive, self.sent = parameters, None, None, False
        self.previous_stamp, self.stamp_at = None, time.monotonic()
        try:
            self.receive = rtde_receive.RTDEReceiveInterface(host, parameters.rate_hz)
            flags = rtde_control.RTDEControlInterface.FLAG_UPLOAD_SCRIPT | rtde_control.RTDEControlInterface.FLAG_NO_WAIT
            self.control = rtde_control.RTDEControlInterface(host, parameters.rate_hz, flags, 50002, 0)
            deadline = time.monotonic()+3.
            while not self.control.isProgramRunning():
                if time.monotonic() > deadline:
                    raise RuntimeError('RTDE controller script did not start; no servo target sent')
                time.sleep(.02)
            if not self.control.setWatchdog(parameters.watchdog_hz):
                raise RuntimeError('Could not enable the controller-side watchdog')
        except BaseException:
            self.close()
            raise

    def state(self):
        stamp = self.receive.getTimestamp()
        now = time.monotonic()
        if not math.isfinite(stamp) or (self.previous_stamp is not None and stamp < self.previous_stamp):
            raise RuntimeError('RTDE controller time is invalid or went backward')
        if stamp != self.previous_stamp:
            self.previous_stamp, self.stamp_at = stamp, now
        if now-self.stamp_at >= self.parameters.stale_s:
            raise RuntimeError('RTDE receive timestamp stopped advancing')
        if not self.control.isProgramRunning():
            raise RuntimeError('Controller program stopped; no automatic restart')
        q, qd = six(self.receive.getActualQ()), six(self.receive.getActualQd())
        scale = self.receive.getSpeedScaling()*self.receive.getTargetSpeedFraction()
        if not math.isfinite(scale) or not 0 < scale <= 1.000001:
            raise RuntimeError('Controller speed scaling is zero/invalid; end trial')
        return q, qd, min(scale, 1.)

    def send(self, q):
        p = self.parameters
        # A failed/raising call may still have delivered bytes. Always attempt
        # the software stop on exit after ANY servo submission attempt.
        self.sent = True
        # servoJ writes input_int_register_0 = 11 (which itself feeds rtde_set_watchdog).
        # Never call kickWatchdog() right after servoJ(): kickWatchdog writes 0 (NO_CMD)
        # to input_int_register_0 ~50 us later, overwriting cmd=11 before CB3's 8 ms cycle reads it.
        if not self.control.servoJ(list(q), p.max_velocity, p.max_acceleration, p.period, p.lookahead_s, p.gain):
            raise RuntimeError('servoJ submission failed; no reconnect/retry')

    def close(self):
        errors = []
        if self.control is not None:
            if self.sent:
                try:
                    if not self.control.servoStop(.5):
                        errors.append('servoStop returned false')
                except Exception as exc:
                    errors.append(f'servoStop: {exc}')
            try:
                self.control.stopScript()
            except Exception as exc:
                errors.append(f'stopScript: {exc}')
            try:
                self.control.disconnect()
            except Exception as exc:
                errors.append(f'control disconnect: {exc}')
            self.control = None
        if self.receive is not None:
            try:
                self.receive.disconnect()
            except Exception as exc:
                errors.append(f'receive disconnect: {exc}')
            self.receive = None
        if errors:
            print('STOP/CLEANUP UNCERTAIN: '+ '; '.join(errors), file=sys.stderr, flush=True)
        return errors


def original_files_unchanged():
    path = ROOT/'.runtime/smooth-trial/baseline-manifest.json'
    manifest = json.loads(path.read_text())
    changed = [name for name, digest in manifest.items()
               if not (ROOT/name).is_file() or hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != digest]
    return dict(checked=len(manifest), changed=changed)


def offline(parameters, output, episode=None, segment_index=0):
    import csv
    p = parameters
    if episode is None:
        records = [(0., (0.,)*6), (.5, (.12, -.08, .06, .1, -.07, .09)),
                   (3., (-.1, .1, -.08, -.06, .09, -.1)), (6., (0.,)*6)]
        initial = (0.,)*6
        source = 'synthetic steps and reversal; not measured robot motion'
        duration = p.duration_s
    else:
        files = sorted((episode/'sync').glob('*.json'), key=lambda f: int(f.stem))
        if not files:
            raise ValueError('Offline episode must contain sync/*.json')
        data = [json.loads(f.read_text()) for f in files]
        groups, group = [], []
        for row in data:
            if group and row['command_unix']-group[-1]['command_unix'] > .30:
                groups.append(group)
                group = []
            group.append(row)
        groups.append(group)
        if not 0 <= segment_index < len(groups):
            raise ValueError(f'Choose segment-index 0..{len(groups)-1}')
        selected = groups[segment_index]
        t0 = selected[0]['command_unix']
        records = [(row['command_unix']-t0, six(row['action'])) for row in selected]
        if any(b[0] <= a[0] for a,b in zip(records,records[1:])):
            raise ValueError('Recorded timestamps must advance')
        initial = six(selected[0]['joints'])
        duration = records[-1][0]+2.
        source = dict(episode=str(episode), segment=segment_index, input_frames=len(records),
                      interpretation='Resample recorded post-mapping targets causally; historical neutral references may be overwritten')
    planner = SmoothPlanner(initial, p)
    goal, cursor = initial, 0
    previous_a = (0.,)*6
    maxima = dict(velocity=0., acceleration=0., jerk=0.)
    with (output/'candidate_125hz.csv').open('x', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s']+[f'{prefix}_{n}' for prefix in ('goal','candidate','velocity','acceleration') for n in UR_NAMES])
        count = math.ceil(duration/p.period)+1
        for tick in range(count):
            t = tick*p.period
            while cursor < len(records) and records[cursor][0] <= t:
                goal = records[cursor][1]
                cursor += 1
            q,v,a = planner.step(goal)
            jerk = tuple((x-y)/p.period for x,y in zip(a,previous_a))
            previous_a = a
            maxima['velocity'] = max(maxima['velocity'], *map(abs,v))
            maxima['acceleration'] = max(maxima['acceleration'], *map(abs,a))
            maxima['jerk'] = max(maxima['jerk'], *map(abs,jerk))
            writer.writerow([t,*goal,*q,*v,*a])
    limits=dict(velocity=p.max_velocity,acceleration=p.max_acceleration,jerk=p.max_jerk)
    if any(maxima[k] > limit+1e-7 for k,limit in limits.items()):
        raise AssertionError(f'Generated trajectory exceeded its limits: {maxima}')
    return dict(mode='offline', source=source, candidates=count, duration_s=duration,
                maxima=maxima, generator_limits_verified=True,
                physical_motion_verified=False, robot_connections_opened=0)


def live(parameters, output, hardware, host):
    p = parameters
    if hardware and p.rate_hz != 125:
        raise ValueError('Hardware trial is fixed to the verified CB3 125 Hz design')
    inputs, logger, robot = RosInputs(), None, None
    stopped = threading.Event()
    gaps, costs, ticks = [], [], 0
    end_reason, stop_errors = 'duration complete', []
    try:
        print('ARM ONLY: no camera/gripper control. s + Enter or Ctrl+C ends the trial.', flush=True)
        print('Hardware mode uploads a control script ONLY after r + Enter.' if hardware else
              'SHADOW: subscriptions and local candidate CSV only; no robot connection.', flush=True)
        if input('Press r + Enter to establish the CURRENT neutral and start, q to exit: ').strip() != 'r':
            return dict(mode='hardware' if hardware else 'shadow', candidates=0, reason='not armed')
        touch, actual = inputs.snapshot(p)
        if hardware:
            owners = [name for name in inputs.node.get_node_names() if name == 'teleop_and_record_node']
            if owners:
                raise RuntimeError('Original teleop node is present. Exit it explicitly before starting another controller.')
            if max(map(abs, actual[3])) > .01:
                raise RuntimeError('Robot is not stationary at arming; no initial motion command sent')
            answers = dashboard_preflight(host)
            (output/'dashboard_before_start.json').write_text(json.dumps(answers,indent=2))
            robot = RtdeServo(host,p)
            q_actual, qd, scale = robot.state()
            if max(map(abs,qd)) > .01:
                raise RuntimeError('Robot moved during startup; no servo target sent')
        else:
            q_actual, scale = actual[0], 1.
        # Recheck source freshness after setup, and anchor using the latest Touch.
        touch, actual = inputs.snapshot(p)
        relative = RelativeTouch(touch[0],q_actual,p.touch_scale)
        planner = SmoothPlanner(q_actual,p)
        logger = AsyncCsv(output/'live_candidates.csv')
        def keyboard():
            while not stopped.is_set():
                try:
                    ready, _, _ = select.select([sys.stdin], [], [], 0.1)
                except (OSError, ValueError):
                    return
                if not ready:
                    continue
                line = sys.stdin.readline()
                if line == '':
                    stopped.set()
                    return
                if line.strip() in ('s', 'q'):
                    stopped.set()
                    return
        kb_thread = threading.Thread(target=keyboard, daemon=True)
        kb_thread.start()
        print(f'ARMED & STREAMING {p.rate_hz:.0f} Hz NOW for {p.duration_s:.1f}s (touch_scale={p.touch_scale}) — move Touch gently; s + Enter or Ctrl+C to stop.', flush=True)
        pacer = Pacer(p)
        start, previous, last_record = time.monotonic(), None, -math.inf
        while not stopped.is_set() and time.monotonic()-start < p.duration_s:
            now = pacer.wait()
            before = now
            if previous is not None:
                gaps.append(now-previous)
            previous = now
            token = robot.control.initPeriod() if robot else None
            touch, actual = inputs.snapshot(p)
            if robot:
                q_actual, qd, scale = robot.state()
                if max(abs(x-y) for x,y in zip(q_actual,planner.position)) > p.tracking_gap_rad:
                    raise RuntimeError('Actual/previous planned target gap exceeds preserved 0.08 rad check')
            else:
                q_actual, scale = actual[0], 1.
            goal = relative.update(touch[0])
            q,v,a = planner.step(goal,scale)
            # Check freshness again after generation before submitting anything.
            check_fresh_samples((touch, actual), p)
            inputs.snapshot(p)
            if time.monotonic()-before > p.period+p.max_lateness_s:
                raise TimeoutError('Candidate calculation overran the trial timing budget')
            if robot:
                robot.send(q)
            if now-last_record >= 1/p.record_hz:
                logger.put([time.time(),now,p.period*scale,*goal,*q,*v,*a,*q_actual])
                last_record = now
            costs.append(time.monotonic()-before)
            ticks += 1
            if robot:
                robot.control.waitPeriod(token)
        if stopped.is_set():
            end_reason = 'operator stop or terminal EOF'
    except KeyboardInterrupt:
        end_reason = 'operator Ctrl+C'
    except Exception as exc:
        end_reason = f'{type(exc).__name__}: {exc}'
        raise
    finally:
        stopped.set()
        if robot:
            stop_errors = robot.close()
        if 'kb_thread' in locals():
            kb_thread.join(timeout=0.5)
        if logger:
            try:
                logger.close()
            except Exception as exc:
                stop_errors.append(f'recording cleanup: {exc}')
        try:
            inputs.close()
        except Exception as exc:
            stop_errors.append(f'ROS cleanup: {exc}')
        report = dict(mode='hardware' if hardware else 'shadow', candidates=ticks, reason=end_reason,
                      stop_request_errors=stop_errors,
                      cycle_gap_s=dict(max=max(gaps,default=0.),mean=sum(gaps)/len(gaps) if gaps else None),
                      calculation_and_submission_max_s=max(costs,default=0.),
                      physical_stopping_verified=False)
        (output/'live_result.json').write_text(json.dumps(report,indent=2))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--mode',choices=('offline','shadow','hardware'),default='offline')
    parser.add_argument('--host',default='192.168.1.120')
    parser.add_argument('--episode',type=Path,help='Offline only: existing episode containing sync/*.json')
    parser.add_argument('--segment-index',type=int,default=0)
    parser.add_argument('--output-root',type=Path,default=ROOT/'.runtime/smooth-trial/runs')
    parser.add_argument('--check-originals',action='store_true')
    for name,default in asdict(Parameters()).items():
        # Legacy gates remain fixed: no weakening flags on the experimental CLI.
        if name in ('stale_s','tracking_gap_rad','max_lateness_s','watchdog_hz'):
            continue
        parser.add_argument('--'+name.replace('_','-'),type=int if name=='gain' else float,default=default)
    args=parser.parse_args()
    if args.check_originals:
        check=original_files_unchanged()
        print(json.dumps(check,indent=2))
        return 1 if check['changed'] else 0
    if args.mode!='offline' and args.episode is not None:
        parser.error('Saved episodes can ONLY be used offline; never replay them to the robot')
    if args.mode=='hardware' and not sys.stdin.isatty():
        parser.error('Hardware trial requires the on-site operator terminal; piped arming is disabled')
    names=asdict(Parameters())
    p=Parameters(**{k:getattr(args,k) for k in names if hasattr(args,k)})
    p.validate()
    output=args.output_root/datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    output.mkdir(parents=True,exist_ok=False)
    (output/'parameters.json').write_text(json.dumps(dict(mode=args.mode,parameters=asdict(p),servoj_t_s=p.period,
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        dependencies={name:version(name) for name in ('ruckig','ur_rtde')},
        provenance=dict(rate='CB3 8 ms design',gain_lookahead_velocity='preserved original values',
                        acceleration_jerk='new experimental trajectory limits; not hardware-calibrated',
                        tracking_stale_duration='original guarded commissioning checks',
                        deadline_watchdog='new trial diagnostics; not physical stop guarantees')),indent=2))
    print(f'Mode={args.mode}; outputs={output}',flush=True)
    report=offline(p,output,args.episode,args.segment_index) if args.mode=='offline' else live(p,output,args.mode=='hardware',args.host)
    (output/'result.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2),flush=True)
    return 0


if __name__=='__main__':
    raise SystemExit(main())
