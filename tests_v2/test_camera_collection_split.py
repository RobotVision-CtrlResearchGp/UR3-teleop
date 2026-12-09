"""Tests for decoupled teleop_v2 UDP state stream + standalone 60 Hz collect_camera_data.py."""

from __future__ import annotations

import ast
import importlib.util
import json
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest

from teleop_v2.io_workers import UdpStatePublisher

ROOT = Path(__file__).resolve().parents[1]


def _load_collector_module():
    spec = importlib.util.spec_from_file_location("collect_camera_data", ROOT / "collect_camera_data.py")
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    import sys

    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


class TestDecoupledCameraCollection60Hz(unittest.TestCase):
    def test_collector_is_strictly_decoupled_from_teleop_v2_and_real(self) -> None:
        source = (ROOT / "collect_camera_data.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        imported_roots: set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    imported_roots.add(alias.name.split(".")[0])
            elif isinstance(node, ast.ImportFrom) and node.module:
                imported_roots.add(node.module.split(".")[0])
        self.assertNotIn("teleop_v2", imported_roots)
        self.assertNotIn("real", imported_roots)

        cfg_path = ROOT / "config" / "camera_collection.json"
        cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
        self.assertEqual(cfg["record_hz"], 30.0)
        self.assertEqual(len(cfg["cameras"]), 2)
        for camera in cfg["cameras"]:
            self.assertEqual((camera["width"], camera["height"], camera["fps"]), (640, 480, 30))

    def test_udp_teleop_to_60hz_collector_mirrors_episodes_and_writes_rgb_only(self) -> None:
        collector = _load_collector_module()
        port = _free_udp_port()
        pub = UdpStatePublisher("127.0.0.1", port)
        pub.start()

        stop_pub = threading.Event()

        def _simulate_teleop_stream() -> None:
            # Wait briefly for collector socket bind, then run 2 short ARMED episodes at ~125 Hz.
            time.sleep(0.15)
            for ep_idx, epoch in ((0, 1), (1, 3)):
                t_end = time.monotonic() + 0.35
                tick = 0
                while time.monotonic() < t_end and not stop_pub.is_set():
                    tick += 1
                    pub.offer_nowait(
                        {
                            "state": "ARMED",
                            "episode": ep_idx,
                            "epoch": epoch,
                            "tick": tick,
                            "record_unix": time.time(),
                            "record_monotonic": time.monotonic(),
                            "committed_q": [0.1, -1.5, 1.8, -1.7, -1.5, -0.3],
                            "actual_q": [0.1, -1.5, 1.8, -1.7, -1.5, -0.3],
                            "actual_qd": [0.0] * 6,
                            "gripper_actual": 140 if ep_idx == 1 else 3,
                            "gripper_requested": 227 if ep_idx == 1 else 3,
                            "gripper_object_status": 2 if ep_idx == 1 else 3,
                            "gripper_motor_current_ma": 110 if ep_idx == 1 else 0,
                        }
                    )
                    time.sleep(0.008)
                pub.offer_nowait(
                    {
                        "state": "PAUSED",
                        "episode": ep_idx,
                        "epoch": epoch + 1,
                        "record_unix": time.time(),
                        "record_monotonic": time.monotonic(),
                        "reason": "test_pause",
                    }
                )
                time.sleep(0.12)

        pub_thread = threading.Thread(target=_simulate_teleop_stream, daemon=True)
        pub_thread.start()
        try:
            with tempfile.TemporaryDirectory() as tmp:
                specs = [collector.CameraSpec(name="camera_0", serial="synthetic", width=32, height=24, fps=60)]
                summary = collector.run_collection(
                    camera_specs=specs,
                    output_root=Path(tmp),
                    record_hz=60.0,
                    sync_mode="timer",
                    trigger="teleop",
                    image_format="npy",
                    teleop_udp_host="127.0.0.1",
                    teleop_udp_port=port,
                    duration_s=1.25,
                    use_fake_cameras=True,
                )
                self.assertEqual(summary["cleanup_errors"], [])
                self.assertEqual(summary["episodes_recorded"], 2)
                self.assertGreaterEqual(summary["total_frames"], 28)
                self.assertGreater(summary["effective_record_hz"], 45.0)
                run_dir = Path(summary["output_dir"])
                for ep in (0, 1):
                    ep_dir = run_dir / f"episode_{ep}"
                    self.assertTrue((ep_dir / "episode_meta.json").exists())
                    rows = [
                        json.loads(line)
                        for line in (ep_dir / "telemetry.jsonl").read_text(encoding="utf-8").splitlines()
                        if line.strip()
                    ]
                    self.assertGreater(len(rows), 10)
                    r0 = rows[0]
                    self.assertEqual(r0["teleop_episode"], ep)
                    self.assertEqual(r0["gripper_object_status"], 2 if ep == 1 else 3)
                    self.assertIsNone(r0["cameras"]["camera_0"]["depth_file"])
                    self.assertTrue((ep_dir / r0["cameras"]["camera_0"]["color_file"]).exists())
                    self.assertEqual(list((ep_dir / "cameras" / "camera_0").glob("*_depth.npy")), [])
        finally:
            stop_pub.set()
            pub_thread.join(timeout=1.5)
            pub.close()


if __name__ == "__main__":
    unittest.main()
