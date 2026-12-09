#!/usr/bin/env python3
"""Check configured nonempty RGB-D streams without connecting to the robot."""
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.camera_adapters import discover_cameras, make_camera

opened = []
try:
    specs = [os.environ.get(f'UR3_CAMERA_{i}', '') for i in range(2)]
    specs = [spec for spec in specs if spec]
    if not specs:
        raise RuntimeError('No camera configured for data collection')
    if len(set(specs)) != len(specs):
        raise RuntimeError('Duplicate camera configuration')
    for index, spec in enumerate(specs):
        kind, serial = spec.split(':', 1)
        devices = discover_cameras(kind)
        if not any(device['serial'] == serial for device in devices):
            raise RuntimeError(f'{spec} not found; discovered: {devices}')
        camera = make_camera(kind, f'camera_{index}', serial, True)
        opened.append(camera)
        camera.start()
        frames = camera.get_latest_frames()
        print(f"OK {spec}: {camera.model}, color={frames['color'].shape}, depth={frames['depth'].shape}", flush=True)
    print(f'{len(specs)} configured camera stream(s) available; no robot commands sent.', flush=True)
except Exception as exc:
    print(f'Camera check failed: {exc}', file=sys.stderr, flush=True)
    sys.exit(1)
finally:
    for camera in reversed(opened):
        camera.stop()
