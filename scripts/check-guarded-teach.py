"""Offline first-trial regressions; all controllers/sockets are mocks."""
import ast
import math
from pathlib import Path
import queue
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from real.teach_guard import NeutralTeachGuard
from real.guarded_teach import GuardedTeach
from sim.mapping import map_touch, TOUCH_NAMES

actual = [1.62, -1.77, 1.48, -1.27, -1.66, -5.80]
touch = [0., .269, -.64, 3.14, -3.15, -4.56]
mapped = map_touch(touch)
guard = NeutralTeachGuard(mapped, actual, 0.)
assert guard.command == actual
for step in range(1, 13):
    desired = mapped.copy()
    desired[0] += .12
    before = guard.command.copy()
    command = guard.step(desired, before, step*.1)
    assert max(abs(a-b) for a, b in zip(command, before)) <= .01000001
assert abs(guard.command[0]-actual[0]-.12) < 1e-8
for bad, measured, stamp in (([float('nan')]*6, actual, .1),
                             ([mapped[0]+.2, *mapped[1:]], actual, .1),
                             (mapped, [actual[0]+.21, *actual[1:]], .1),
                             (mapped, [actual[0]+.09, *actual[1:]], .1),
                             (mapped, actual, .31)):
    guard = NeutralTeachGuard(mapped, actual, 0.)
    try:
        guard.step(bad, measured, stamp)
    except ValueError:
        assert guard.command == actual
    else:
        raise AssertionError('Rejected input produced a command')
wrap = NeutralTeachGuard([0]*5+[math.pi-.01], actual, 0.)
assert 0 < wrap.step([0]*5+[-math.pi+.01], actual, .1)[-1]-actual[-1] <= .01000001

# Wider hand motion, identical robot envelope and speed limit.
scaled = NeutralTeachGuard(mapped, actual, 0., touch_scale=.25)
desired = [mapped[0]+.5, *mapped[1:]]
for index in range(1, 21):
    previous = scaled.command.copy()
    result = scaled.step(desired, previous, index*.1)
    assert max(abs(a-b) for a, b in zip(previous, result)) <= .01000001
assert abs(result[0]-actual[0]-.125) < 1e-8
try:
    scaled.step([mapped[0]+.7, *mapped[1:]], result, 2.1)
except ValueError:
    pass
else:
    raise AssertionError('Scaling bypassed robot displacement bound')
for invalid in [0., -1., 2., float('nan'), float('inf')]:
    try:
        NeutralTeachGuard(mapped, actual, 0., touch_scale=invalid)
    except ValueError:
        pass
    else:
        raise AssertionError('Invalid Touch gain accepted')

# Clamp mode accepts wider hand motion without widening robot travel or speed.
clamped = NeutralTeachGuard(mapped, actual, 0., touch_scale=.25, input_limit='clamp')
for index in range(1, 101):
    sign = 1 if index <= 40 else -1
    request = [v+sign*2 for v in mapped]
    previous = clamped.command.copy()
    result = clamped.step(request, previous, index*.1)
    assert max(abs(a-b) for a, b in zip(previous, result)) <= .01000001
    assert max(abs(a-b) for a, b in zip(actual, result)) <= .15000001
    assert clamped.limited_joints == tuple(range(6))
assert max(abs(a-b+.15) for a, b in zip(result, actual)) < 1e-8
clamped.step(mapped, result, 10.1)
assert clamped.limited_joints == ()
for bad, measured, stamp in (([float('nan')]*6, actual, .1),
                             (mapped, [actual[0]+.21, *actual[1:]], .1),
                             (mapped, [actual[0]+.09, *actual[1:]], .1),
                             (mapped, actual, .31)):
    clamped = NeutralTeachGuard(mapped, actual, 0., touch_scale=.25, input_limit='clamp')
    try:
        clamped.step(bad, measured, stamp)
    except ValueError:
        assert clamped.command == actual
    else:
        raise AssertionError('Clamping bypassed a feedback, numeric or timing gate')

# Configured travel must also reach the feedback monitor, without changing speed.
expanded = NeutralTeachGuard(mapped, actual, 0., joint_range_rad=[math.radians(20)]*6)
request = [v+.3 for v in mapped]
for index in range(1, 36):
    previous = expanded.command.copy()
    result = expanded.step(request, previous, index*.1)
    assert max(abs(a-b) for a, b in zip(previous, result)) <= .01000001
assert max(abs(a-b-.3) for a, b in zip(result, actual)) < 1e-8
ranges = [math.radians(v) for v in (10, 12, 15, 20, 25, 30)]
asymmetric = NeutralTeachGuard(mapped, actual, 0., input_limit='clamp', joint_range_rad=ranges)
for index in range(1, 61):
    previous = asymmetric.command.copy()
    result = asymmetric.step([v+1 for v in mapped], previous, index*.1)
    assert all(abs(value-neutral) <= bound+1e-8 for value, neutral, bound in zip(result, actual, ranges))
    assert max(abs(a-b) for a, b in zip(previous, result)) <= .01000001
assert all(abs(value-neutral-bound) < 1e-8 for value, neutral, bound in zip(result, actual, ranges))
for invalid in ([0]*6, [-.1]*6, [float('nan')]*6, [float('inf')]*6, [math.pi+.01]*6, [.2]*5):
    try:
        NeutralTeachGuard(mapped, actual, 0., joint_range_rad=invalid)
    except ValueError:
        pass
    else:
        raise AssertionError('Invalid joint range accepted')

# Operator-requested continuous 1:1 mapping: no relative target/measurement box.
for source, destination, sign in ((0, 0, 1), (1, 1, -1), (2, 2, -1),
                                  (3, 4, 1), (4, 3, 1), (5, 5, 1)):
    direct = NeutralTeachGuard(mapped, actual, 0., touch_scale=1., input_limit='none')
    assert direct.joint_range is None and direct.command == actual
    changed = touch.copy()
    changed[source] += .4
    for index in range(1, 51):
        previous = direct.command.copy()
        result = direct.step(map_touch(changed), previous, index*.1)
        assert max(abs(a-b) for a, b in zip(previous, result)) <= .01000001
        assert direct.limited_joints == ()
    for joint in range(6):
        assert abs(result[joint]-actual[joint]-(sign*.4 if joint == destination else 0)) < 1e-8

# Go past a full turn in either direction without flipping at +/-pi or 2pi.
for sign in (-1, 1):
    direct = NeutralTeachGuard([0]*6, actual, 0., input_limit='none')
    for index in range(1, 701):
        angle = sign*index*.01
        request = [0]*5+[math.atan2(math.sin(angle), math.cos(angle))]
        previous = direct.command.copy()
        result = direct.step(request, previous, index*.1)
        assert abs(result[-1]-actual[-1]-angle) < 1e-8
        assert sign*(result[-1]-previous[-1]) > 0

# Removing the displacement box must preserve numeric/timing/tracking rejection.
for bad, measured, stamp in (([float('nan')]*6, actual, .1),
                             (mapped, [actual[0]+.09, *actual[1:]], .1),
                             (mapped, actual, .31)):
    direct = NeutralTeachGuard(mapped, actual, 0., input_limit='none')
    try:
        direct.step(bad, measured, stamp)
    except ValueError:
        assert direct.command == actual
        assert direct.previous_mapped == mapped and direct.continuous_delta == [0.]*6
    else:
        raise AssertionError('Unbounded relative mapping bypassed feedback/numeric/timing rejection')

calls = []
class Grip:
    GTO = 'GTO'
    active = False
    def is_active(self): return self.active
    def get_current_position(self): return 3
    def move(self, *args): calls.append(('gripper_move', args))
    def _set_var(self, *args): calls.append(('gripper_stop', args))

class Robot:
    def __init__(self, *args, **kwargs):
        if kwargs.get('is_use_robotiq85', True):
            self.gripper = Grip()
        self.tcp_host_ip = 'mock'
        self.cmd_socket = SimpleNamespace(sendall=lambda b: calls.append(('wire', b)))
    def move_j(self, *args): calls.append(('home', args))
    def stop_j(self): self.cmd_socket.sendall(b'stopj(0.5)\n')
    def servo_j(self, q, **kwargs):
        calls.append(('servoj', q))
        return 'servoj(mock)\n'

class Trial(GuardedTeach):
    def get_logger(self):
        return SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None,
                               error=lambda *a, **k: None)

# Extract the actual startup method, keeping all device APIs replaced by mocks.
tree = ast.parse((ROOT/'teleop_unified.py').read_text())
cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'TeleopAndRecordNode')
setup = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'setup_robot')
ns = dict(UR_Robot=Robot, np=SimpleNamespace(asarray=lambda x: x), os=__import__('os'))
exec(compile(ast.Module(body=[setup], type_ignores=[]), '<production-startup>', 'exec'), ns)
Trial.setup_robot = ns['setup_robot']

cache = ROOT/'.runtime/teach-checks'
cache.mkdir(parents=True, exist_ok=True)
with tempfile.TemporaryDirectory(dir=cache) as temporary:
    trial = Trial()
    trial.guarded_teach = True
    trial.gripper_enabled = True
    trial.recording_enabled = True
    trial.teach_touch_scale = 1.
    trial.teach_input_limit = 'pause'
    trial.teach_joint_range = [.15]*6
    trial.gripper_options = {}
    trial.gripper_speed, trial.gripper_force = 30, 20
    trial.home_position_rad = [0]*6
    trial.setup_robot()
    assert calls == [], 'Guarded startup issued a command'
    # Positive control: the same diagnostic sees legacy Home and gripper open.
    trial.guarded_teach = False
    trial.setup_robot()
    assert [c[0] for c in calls] == ['home', 'gripper_move']
    calls.clear()
    trial.guarded_teach = True
    trial.root_data_dir = temporary
    trial.current_iteration = trial.frame_count = 0
    (Path(temporary)/'0').mkdir()
    trial.is_teleop_active = trial.is_recording = False
    trial.teach_lock = threading.RLock()
    trial.command_log_file = None
    trial.teach_guard = None
    trial.command_period = .1
    trial.servoj_lookahead, trial.servoj_gain = .2, 150
    trial.teach_feedback = (actual, time.monotonic(), time.time())
    trial.save_queue = queue.Queue()
    trial.num_cameras, trial.cameras = 0, []
    def dashboard(mode):
        answers = iter([b'Connected\n', f'Robotmode: {mode}\n'.encode(),
                        b'Safetymode: NORMAL\n', b'Program running: false\n'])
        stream = SimpleNamespace(readline=lambda: next(answers), write=lambda b: None)
        sock = SimpleNamespace(settimeout=lambda t: None, makefile=lambda *a, **k: stream)
        class Connection:
            def __enter__(self): return sock
            def __exit__(self, *args): pass
        return Connection()
    with patch('real.guarded_teach.socket.create_connection', lambda *a, **k: dashboard('IDLE')):
        trial.teach_key('r')
    assert not trial.is_teleop_active and calls == []
    with patch('real.guarded_teach.socket.create_connection', lambda *a, **k: dashboard('RUNNING')):
        trial.teach_key('r')
        assert not trial.is_teleop_active and calls == [], 'Inactive gripper bypassed arming gate'
        trial.robot.gripper.active = True
        trial.teach_key('r')
    assert trial.is_teleop_active and calls == [], 'Arming alone issued motion'
    stamp = time.time()
    msg = SimpleNamespace(name=list(TOUCH_NAMES), position=touch,
                          header=SimpleNamespace(stamp=SimpleNamespace(sec=int(stamp),
                                                   nanosec=int((stamp-int(stamp))*1e9))))
    trial.teach_phantom(msg)
    assert trial.teach_guard is not None and calls == [], 'Neutral capture issued motion'
    trial.teach_last_input = time.monotonic()-1
    trial.teach_watchdog()
    assert not trial.is_teleop_active
    assert [c[0] for c in calls] == ['wire', 'gripper_stop']
    before = calls.copy()
    trial.teach_phantom(msg)
    assert calls == before, 'Fresh input automatically rearmed after a stop'

    # Same production control path without recording: no camera reads or samples.
    calls.clear()
    trial.recording_enabled = False
    trial.teach_touch_scale = .25
    trial.teach_feedback = (actual, time.monotonic(), time.time())
    with patch('real.guarded_teach.socket.create_connection', lambda *a, **k: dashboard('RUNNING')):
        trial.teach_key('r')
    assert trial.is_teleop_active and not trial.is_recording and calls == []
    stamp = time.time()
    msg.header.stamp = SimpleNamespace(sec=int(stamp), nanosec=int((stamp-int(stamp))*1e9))
    trial.teach_phantom(msg)
    assert calls == []
    trial.teach_guard.last_time -= .11
    trial.teach_phantom(msg)
    assert [c[0] for c in calls] == ['servoj']
    assert trial.save_queue.empty() and trial.frame_count == 0
    button = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '_button_callback_impl')
    button_ns = {}
    exec(compile(ast.Module(body=[button], type_ignores=[]), '<production-buttons>', 'exec'), button_ns)
    trial.grey_button_prev = trial.white_button_prev = trial.both_buttons_prev = False
    button_ns['_button_callback_impl'](trial, SimpleNamespace(buttons=[1, 1]))
    assert not trial.is_recording, 'Buttons enabled disabled dataset recording'

    # Production callbacks propagate the operator-selected unrestricted mapping.
    trial.teach_pause('finish mocked recording-disabled trial')
    calls.clear()
    trial.teach_touch_scale, trial.teach_input_limit, trial.teach_joint_range = 1., 'none', None
    trial.teach_feedback = (actual, time.monotonic(), time.time())
    with patch('real.guarded_teach.socket.create_connection', lambda *a, **k: dashboard('RUNNING')):
        trial.teach_key('r')
    assert trial.is_teleop_active and calls == []
    msg.position = touch.copy()
    stamp = time.time()
    msg.header.stamp = SimpleNamespace(sec=int(stamp), nanosec=int((stamp-int(stamp))*1e9))
    trial.teach_phantom(msg)
    assert calls == [] and trial.teach_guard.joint_range is None
    reference = __import__('json').loads((Path(temporary)/'0/teach_reference.json').read_text())
    assert reference['limits']['joint_delta_rad'] is None and reference['touch_scale'] == 1.
    assert reference['limits']['measured_margin_rad'] is None
    assert reference['mapping'] == 'continuous relative joints'
    msg.position = [touch[0]+.4, *touch[1:]]
    trial.teach_guard.last_time -= .11
    trial.teach_phantom(msg)
    assert trial.is_teleop_active and [c[0] for c in calls] == ['servoj']

    # Arm-only startup, arming, following and stopping never require a gripper.
    trial.teach_pause('finish mocked recording-disabled trial')
    calls.clear()
    trial.gripper_enabled = False
    trial.teach_input_limit = 'clamp'
    trial.teach_joint_range, trial.teach_touch_scale = [.15]*6, .25
    trial.setup_robot()
    assert not hasattr(trial.robot, 'gripper') and calls == []
    trial.teach_feedback = (actual, time.monotonic(), time.time())
    with patch('real.guarded_teach.socket.create_connection', lambda *a, **k: dashboard('RUNNING')):
        trial.teach_key('r')
    assert trial.is_teleop_active and calls == []
    stamp = time.time()
    msg.header.stamp = SimpleNamespace(sec=int(stamp), nanosec=int((stamp-int(stamp))*1e9))
    trial.teach_phantom(msg)
    msg.position = [touch[0]+1., *touch[1:]]
    trial.teach_guard.last_time -= .11
    trial.teach_phantom(msg)
    assert [c[0] for c in calls] == ['servoj'] and trial.save_queue.empty()
    assert trial.is_teleop_active and trial.teach_guard.limited_joints == (0,)
    trial.keyboard_thread_running = True
    trial.teach_key('q')
    assert [c[0] for c in calls] == ['servoj', 'wire']
    assert not trial.is_teleop_active and trial.keyboard_thread_running
    # Repeated q while paused does not send another stop or exit.
    previous_calls = calls.copy()
    trial.teach_key('q')
    assert calls == previous_calls and trial.keyboard_thread_running
    trial.teach_phantom(msg)
    assert calls == previous_calls, 'Input rearmed after q pause'
    with patch.dict(sys.modules, {'rclpy': SimpleNamespace(shutdown=lambda: calls.append(('shutdown',)))}):
        trial.teach_key('\x03')
    assert not trial.keyboard_thread_running
    assert calls == previous_calls+[('shutdown',)]

# USB polling, stopping, recovery and command failures use production callbacks.
from real.robotiq_modbus import GripperStatus
usb_calls = []
class UsbGrip:
    # Deliberately has no native GTO/_set_var API.
    error = None
    state = GripperStatus(1, 3, 0, 0, 0, 0, 23, 0)
    def read_status(self):
        usb_calls.append('read')
        if self.error:
            raise self.error
        return self.state
    def stop(self): usb_calls.append('stop')
    def require_ready(self):
        state = self.read_status()
        if not state.ready:
            raise RuntimeError('USB not ready')
        return state
    def move(self, *args):
        usb_calls.append('move')
        raise RuntimeError('simulated command CRC failure')

with tempfile.TemporaryDirectory(dir=cache) as temporary:
    trial = Trial()
    trial.guarded_teach = True
    trial.root_data_dir = temporary
    trial.current_iteration = trial.frame_count = 0
    trial.gripper_options = {'gripper_backend': 'usb_modbus'}
    trial.gripper_enabled = True
    trial.teach_lock = threading.RLock()
    trial.is_teleop_active = trial.is_recording = False
    trial.command_log_file = None
    grip = UsbGrip()
    arm_calls = []
    trial.robot = SimpleNamespace(gripper=grip,
        cmd_socket=SimpleNamespace(sendall=lambda b: arm_calls.append(b)))
    trial.robot.stop_j = lambda: trial.robot.cmd_socket.sendall(b'stopj(0.5)\n')
    trial.grey_button_held = trial.white_button_held = False
    trial.teach_gripper_poll()
    assert usb_calls == ['read'] and arm_calls == [], 'Paused poll actuated hardware'
    assert trial.usb_gripper_status['ready']
    assert __import__('json').loads((Path(temporary)/'operator_status.json').read_text())['usb_gripper']['actual_position'] == 23
    # The sole serial owner publishes actual feedback, with explicit raw units.
    trial.gripper_options.update(gripper_open_position=3, gripper_closed_position=227)
    published = []
    trial.gripper_feedback_pub = SimpleNamespace(publish=lambda msg: published.append(__import__('json').loads(msg.data)))
    trial.gripper_feedback_type = SimpleNamespace
    trial.teach_gripper_poll()
    assert published[-1]['valid'] and published[-1]['actual_position'] == 23
    assert published[-1]['units'] == 'raw_encoder_0_255'
    # Active CRC loss pauses, attempts both stops and does not replay a move.
    trial.is_teleop_active = trial.is_recording = True
    trial.grey_button_held = True
    grip.error = RuntimeError('simulated feedback CRC failure')
    trial.teach_gripper_poll()
    assert not trial.is_teleop_active and not trial.is_recording
    assert not trial.grey_button_held and usb_calls[-2:] == ['read', 'stop']
    assert arm_calls == [b'stopj(0.5)\n']
    assert not published[-1]['valid'] and 'actual_position' not in published[-1]
    usb_calls.clear()
    trial.teach_gripper_poll()
    assert usb_calls == ['read'], 'Repeated paused failure replayed stop/motion'
    # Communication recovery stays paused; fault 9 is never treated as ready.
    grip.error = None
    trial.teach_gripper_poll()
    assert trial.usb_gripper_error is None and not trial.is_teleop_active
    assert __import__('json').loads((Path(temporary)/'operator_status.json').read_text())['reason'].startswith('USB gripper feedback error:')
    trial.is_teleop_active = trial.is_recording = True
    grip.state = GripperStatus(1, 3, 0, 0, 9, 0, 23, 0)
    trial.teach_gripper_poll()
    assert not trial.is_teleop_active and trial.usb_gripper_error is not None
    grip.state = GripperStatus(1, 3, 0, 0, 0, 0, 23, 0)
    trial.teach_gripper_poll()
    assert not trial.is_teleop_active and trial.usb_gripper_error is None
    # A failed arm stop must not suppress the independent USB stop attempt.
    def broken_arm_stop(data): raise ConnectionError('arm socket closed')
    trial.robot.cmd_socket.sendall = broken_arm_stop
    trial.is_teleop_active = True
    usb_calls.clear()
    trial.teach_pause('operator pause')
    assert usb_calls == ['stop']
    # Run real button/hold methods; a command error pauses without a retry.
    methods = ['button_callback', '_button_callback_impl', 'gripper_hold_timer_callback',
               'step_gripper_from_buttons', 'set_binary_gripper']
    for method in methods:
        definition = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == method)
        namespace = {'time': time}
        exec(compile(ast.Module(body=[definition], type_ignores=[]), '<production-usb-buttons>', 'exec'), namespace)
        setattr(Trial, method, namespace[method])
    trial.gripper_control_mode = 'binary'
    trial.recording_enabled = True
    trial.gripper_speed, trial.gripper_force = 30, 20
    trial.grey_button_prev = trial.white_button_prev = trial.both_buttons_prev = False
    trial.is_teleop_active = trial.is_recording = True
    usb_calls.clear()
    trial.button_callback(SimpleNamespace(buttons=[1, 0]))
    assert usb_calls == ['move', 'stop'] and not trial.is_teleop_active
    trial.button_callback(SimpleNamespace(buttons=[1, 0]))
    assert usb_calls == ['move', 'stop'], 'Paused button retried motion'
    # Binary mode must not be turned into continuous stepping by the hold timer.
    trial.is_teleop_active = True
    trial.step_gripper_from_buttons = lambda **kwargs: usb_calls.append('step')
    usb_calls.clear()
    trial.gripper_hold_timer_callback()
    assert usb_calls == []
    trial.gripper_control_mode = 'continuous'
    def failed_step(**kwargs):
        usb_calls.append('step')
        raise RuntimeError('hold CRC')
    trial.step_gripper_from_buttons = failed_step
    trial.gripper_hold_timer_callback()
    assert usb_calls == ['step', 'stop'] and not trial.is_teleop_active
    # A sample can age during a USB read even if it was fresh at callback entry.
    # Such a sample must not produce a servoj after the read returns.
    trial.is_teleop_active = True
    trial.is_recording = False
    trial.command_period = .1
    trial.teach_feedback = (actual, time.monotonic(), time.time())
    trial.save_queue = queue.Queue()
    trial.teach_guard = SimpleNamespace(last_time=time.monotonic()-1,
        limited_joints=(), step=lambda *args: actual)
    trial.teach_limit_notified = False
    trial.robot.servo_j = __import__('unittest.mock', fromlist=['Mock']).Mock()
    wall = time.time()
    stamp = SimpleNamespace(sec=int(wall), nanosec=int((wall-int(wall))*1e9))
    input_msg = SimpleNamespace(name=list(TOUCH_NAMES), position=touch,
                               header=SimpleNamespace(stamp=stamp))
    io_finished = [False]
    def aged_usb_read():
        io_finished[0] = True
        return grip.state
    grip.require_ready = aged_usb_read
    with patch('real.guarded_teach.time.time', lambda: wall+(.31 if io_finished[0] else 0)):
        trial.teach_phantom(input_msg)
    trial.robot.servo_j.assert_not_called()
    assert not trial.is_teleop_active, 'USB read allowed an aged input to actuate the arm'

# Exercise the actual UR_Robot constructor with sockets mocked as well.
from UR_Robot import UR_Robot
connections = []
class FakeSocket:
    def connect(self, address): connections.append(address)
    def close(self): pass
class FakeCommandChannel:
    def __init__(self, host): connections.append((host, 30002))
    def close(self): pass
with patch('UR_Robot.connect_gripper', side_effect=AssertionError('Gripper backend touched')), \
     patch('UR_Robot.ScriptCommandChannel', FakeCommandChannel), \
     patch('UR_Robot.socket.socket', side_effect=lambda *a, **k: FakeSocket()):
    robot = UR_Robot('mock', is_use_robotiq85=False, is_use_camera=False)
    assert not hasattr(robot, 'gripper')
    robot.disconnect()
assert [port for _, port in connections] == [30002, 30003]
print('GUARDED_TEACH_CHECK_OK: neutral/rate/range/NaN/wrap/stale/startup/IDLE/gripper/rearm/USB-poll-stop-recovery-buttons; all devices mocked')
