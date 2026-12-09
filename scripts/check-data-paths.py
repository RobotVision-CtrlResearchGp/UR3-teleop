"""Exercise recording directory/CSV paths without importing or starting a robot."""
import ast
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from real.data_paths import resolve_data_root

# Execute the production directory methods alone: never call the ROS node's
# constructor, camera setup, setup_robot, or any real controller methods.
tree = ast.parse((ROOT / 'teleop_unified.py').read_text())
node_class = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'TeleopAndRecordNode')
namespace = dict(os=os, datetime=datetime, csv=csv, json=json)
methods = ('setup_data_collection', 'create_iteration_directories', 'setup_command_logging')
for method in node_class.body:
    if isinstance(method, ast.FunctionDef) and method.name in methods:
        exec(compile(ast.Module(body=[method], type_ignores=[]), str(ROOT/'teleop_unified.py'), 'exec'), namespace)


class RecordingPaths:
    def get_logger(self):
        return SimpleNamespace(info=lambda message: None)


for name in methods:
    setattr(RecordingPaths, name, namespace[name])

checks = []
cache = ROOT / '.runtime/path-checks'
cache.mkdir(parents=True, exist_ok=True)
with tempfile.TemporaryDirectory(dir=cache) as temporary, patch.dict(os.environ):
    temporary = Path(temporary)
    os.environ.pop('UR3_DATA_DIR', None)
    original_cwd = Path.cwd()
    try:
        os.chdir(temporary)
        assert resolve_data_root() == ROOT/'data'
        checks.append('Direct Python default is project/data even from another working directory')
        config_root = subprocess.check_output(
            ['bash', '-c', 'source "$1"; printf "%s" "$UR3_DATA_DIR"', '--', str(ROOT/'config/jj-ur3.env')],
            text=True)
        assert Path(config_root) == resolve_data_root()
        checks.append('Local shell config and Python default agree')
        os.environ['UR3_DATA_DIR'] = str(temporary/'configured')
        assert resolve_data_root() == temporary/'configured'
        assert resolve_data_root(temporary/'explicit') == temporary/'explicit'
        checks.append('Explicit save path overrides environment; environment overrides default')
        os.environ['HOME'] = str(temporary/'home')
        selected = resolve_data_root('~/recordings with spaces')
        assert selected == temporary/'home/recordings with spaces'
        assert resolve_data_root('relative data') == temporary/'relative data'
        checks.append('Tilde, spaces and relative paths resolve to actual local directories')
        recording = RecordingPaths()
        recording.save_path = str(selected)
        recording.num_cameras, recording.save_depth = 1, True
        recording.guarded_teach = recording.recording_enabled = recording.gripper_enabled = True
        recording.control_mode, recording.control_rate = 'servoj', 10
        recording.teach_touch_scale, recording.teach_joint_range = .25, [.15]*6
        recording.teach_input_limit = 'pause'
        recording.gripper_options = dict(gripper_backend='usb_modbus',
            gripper_serial_port='/dev/mock-gripper', gripper_open_position=3,
            gripper_closed_position=227, activate_gripper=False)
        recording.gripper_speed, recording.gripper_force = 30, 20
        recording.setup_data_collection()
        run = Path(recording.root_data_dir)
        assert run.parent == selected
        for name in ('joint_states', 'actions', 'pose_states', 'pose_actions',
                     'camera_0', 'camera_0_depth'):
            assert (run/'0'/name).is_dir(), name
        assert not (run/'0/camera_1').exists() and not (run/'0/camera_1_depth').exists()
        manifest = json.loads((run/'session_config.json').read_text())
        assert manifest['gripper']['gripper_backend'] == 'usb_modbus'
        assert manifest['gripper']['position_units'] == 'raw_encoder_0_255'
        assert manifest['gripper']['gripper_closed_position'] == 227
        assert manifest['gripper']['activate_gripper'] is False
        recording.setup_command_logging()
        command_log = Path(recording.command_log_file.name)
        recording.command_log_file.close()
        assert command_log.parent == selected/'cmds'
        with command_log.open() as stream:
            assert next(csv.reader(stream)) == ['timestamp_unix_s', 'control_mode', 'urscript']
        assert not (temporary/'~').exists()
        checks.append('Production methods save single-camera RGB-D, CSV and USB gripper manifest without a phantom second camera')
        recording.save_path = str(temporary/'continuous')
        recording.teach_touch_scale, recording.teach_joint_range, recording.teach_input_limit = 1., None, 'none'
        recording.setup_data_collection()
        manifest = json.loads((Path(recording.root_data_dir)/'session_config.json').read_text())
        assert manifest['touch_scale'] == 1. and manifest['joint_range_rad'] is None
        assert manifest['touch_input_limit'] == 'none' and manifest['joint_mapping'] == 'continuous relative joints'
        checks.append('Continuous one-to-one joint mapping manifest explicitly records the absent relative range')
    finally:
        os.chdir(original_cwd)
print(json.dumps(dict(passed=True, checks=checks, scope='Offline filesystem only; no ROS or hardware initialization'),
                 indent=2))
