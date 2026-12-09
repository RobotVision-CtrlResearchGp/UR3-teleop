"""Completed-only review, preservation, and live writer isolation using temporary data."""
import json
import errno
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from camera_episode_review import EpisodeReviewStore
from collect_camera_data import AsyncEpisodeWriter, CameraSpec, FramePacket, run_collection


def frame(episode, index=0):
    now = time.monotonic()
    packet = FramePacket("camera_0", np.zeros((8, 8, 3), dtype=np.uint8), time.time(), now, index, 0.0)
    return dict(episode=episode, frame=index, record_monotonic=now,
                camera_packets={"camera_0": packet})


class TestCameraEpisodeReview(unittest.TestCase):
    def test_changed_save_directory_moves_completed_data_and_persists_next_session_default(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            root = base / "collect-session"
            root.mkdir()
            config = base / "camera.json"
            config.write_text(json.dumps({"output_root": "old", "record_hz": 30}))
            writer = AsyncEpisodeWriter(root, review_required=True)
            writer.start_episode(0, {})
            writer.enqueue_nowait(frame(0))
            writer.close()
            store = EpisodeReviewStore(root)
            chosen = base / "chosen"
            store.set_save_directory(chosen, config)
            self.assertEqual(json.loads(config.read_text()), {"output_root": str(chosen), "record_hz": 30})
            target = store.decide(0, "keep")
            self.assertEqual(target, chosen / root.name / "episode_0")
            row = json.loads((target / "telemetry.jsonl").read_text().splitlines()[0])
            self.assertTrue((target / row["cameras"]["camera_0"]["color_file"]).exists())
            self.assertEqual(json.loads((target / "episode_status.json").read_text())["saved_path"], str(target))
            with self.assertRaises(ValueError):
                store.set_save_directory(root / "pending/nested")
            with self.assertRaises(OSError):
                store.set_save_directory(base / "failed", base / "missing-config.json")
            self.assertEqual(store.save_directory, chosen)

    def test_cross_disk_copy_failure_preserves_pending_then_successfully_retries(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            root = base / "collect-cross-device"
            root.mkdir()
            writer = AsyncEpisodeWriter(root, review_required=True)
            writer.start_episode(0, {})
            writer.enqueue_nowait(frame(0))
            writer.close()
            store = EpisodeReviewStore(root)
            store.set_save_directory(base / "other-disk")
            source = root / "pending/episode_0"
            original_rename = Path.rename

            def cross_device(path, target):
                if path == source:
                    raise OSError(errno.EXDEV, "cross-device test")
                return original_rename(path, target)

            with patch.object(Path, "rename", cross_device):
                with patch("camera_episode_review.shutil.copytree", side_effect=OSError("copy failure")):
                    with self.assertRaisesRegex(OSError, "copy failure"):
                        store.decide(0, "keep")
                self.assertEqual(len(store.pending()), 1)
                self.assertFalse((store.keep_parent() / "episode_0").exists())
                target = store.decide(0, "keep")
            self.assertTrue((target / "cameras/camera_0/000000_color.npy").exists())
            self.assertFalse(source.exists())
            self.assertEqual(store.pending(), [])

    def test_review_waits_for_flush_and_kept_episode_is_not_recreated(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            writer = AsyncEpisodeWriter(root, review_required=True)
            store = EpisodeReviewStore(root)
            entered, release = threading.Event(), threading.Event()
            original = writer._save_color

            def slow_save(path, pixels):
                entered.set()
                if not release.wait(3):
                    raise TimeoutError("test did not release writer")
                original(path, pixels)

            try:
                with patch.object(writer, "_save_color", slow_save):
                    writer.start_episode(0, {})
                    writer.enqueue_nowait(frame(0))
                    self.assertTrue(entered.wait(2))
                    writer.finish_episode_nowait(0, "operator_pause")
                    self.assertEqual(store.pending(), [])
                    with self.assertRaisesRegex(ValueError, "still recording"):
                        store.decide(0, "discard")
                    release.set()
                    deadline = time.monotonic() + 3
                    while not store.pending() and time.monotonic() < deadline:
                        time.sleep(.01)
                self.assertEqual(store.pending()[0]["frames"], 1)
                target = store.decide(0, "keep")
                self.assertEqual(len((target / "telemetry.jsonl").read_text().splitlines()), 1)
                self.assertTrue((target / "cameras/camera_0/000000_color.npy").exists())
                # A subsequent round continues writing without touching the moved, completed episode.
                writer.start_episode(1, {})
                writer.enqueue_nowait(frame(1))
            finally:
                release.set()
                writer.close()
            self.assertFalse((root / "pending/episode_0").exists())
            self.assertEqual(json.loads((target / "episode_status.json").read_text())["state"], "kept")
            self.assertEqual([row["episode"] for row in store.pending()], [1])

    def test_discard_is_recoverable_and_repeated_decision_cannot_affect_other_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            writer = AsyncEpisodeWriter(root, review_required=True)
            for ep in (0, 1):
                writer.start_episode(ep, {})
                writer.enqueue_nowait(frame(ep))
                writer.finish_episode_nowait(ep, "pause")
            writer.close()
            store = EpisodeReviewStore(root)
            target = store.decide(0, "discard")
            self.assertEqual(target, root / "discarded/episode_0")
            self.assertTrue((target / "cameras/camera_0/000000_color.npy").exists())
            self.assertEqual(json.loads((target / "episode_status.json").read_text())["state"], "discarded")
            self.assertFalse((root / "episode_0").exists())
            with self.assertRaises(OSError):
                store.decide(0, "keep")
            self.assertEqual([row["episode"] for row in store.pending()], [1])
            with self.assertRaises(ValueError):
                store.decide(-1, "discard")

    def test_writer_failure_does_not_publish_partial_episode_as_reviewable(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = AsyncEpisodeWriter(Path(tmp), review_required=True)
            with patch.object(writer, "_save_color", side_effect=OSError("disk failure")):
                writer.start_episode(0, {})
                writer.enqueue_nowait(frame(0))
                with self.assertRaisesRegex(RuntimeError, "disk failure"):
                    writer.close()
            self.assertEqual(EpisodeReviewStore(Path(tmp)).pending(), [])
            self.assertTrue((Path(tmp) / "pending/episode_0/episode_meta.json").exists())

    def test_collector_exit_preserves_unconfirmed_episode_and_flushes_all_rows(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = run_collection(camera_specs=[CameraSpec("camera_0", "fake", 16, 12, 60)],
                                    output_root=Path(tmp), trigger="always", teleop_udp_port=0,
                                    use_fake_cameras=True, duration_s=.2,
                                    review_episodes=True, review_ui=False)
            self.assertEqual(result["cleanup_errors"], [])
            root = Path(result["output_dir"])
            pending = EpisodeReviewStore(root).pending()
            self.assertEqual(len(pending), 1)
            self.assertEqual(pending[0]["frames"], result["total_frames"])
            self.assertEqual(result["writer_stats"]["written"], result["total_frames"])
            rows = (root / "pending/episode_0/telemetry.jsonl").read_text().splitlines()
            self.assertEqual(len(rows), result["total_frames"])
            self.assertFalse((root / "episode_0").exists())


if __name__ == "__main__":
    unittest.main()
