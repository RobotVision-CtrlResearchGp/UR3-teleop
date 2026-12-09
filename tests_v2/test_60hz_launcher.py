"""Exercise launcher failure and cleanup paths with isolated fake child processes."""
import importlib.util
import io
from contextlib import redirect_stdout
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("launcher_60hz", ROOT / "scripts/run-60hz-test.py")
launcher = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launcher)


class Test60HzLauncher(unittest.TestCase):
    def test_desktop_plan_displays_collector_frames_without_reopening_camera_in_teleop(self):
        collector, teleop = launcher.command_plan("hardware", Path("/tmp/plan-only"), "npy")
        self.assertIn("--local-preview", collector)
        self.assertIn("--review-episodes", collector)
        self.assertNotIn("--camera", teleop)
        self.assertNotIn("--local-preview", teleop)
        self.assertIn("--no-recording", teleop)

    def test_camera_failure_never_starts_teleop(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            marker = output / "teleop-started"
            with self.assertRaisesRegex(RuntimeError, "相机启动失败"):
                launcher.supervise(
                    [sys.executable, "-c", "raise SystemExit(7)"],
                    [sys.executable, "-c", f"from pathlib import Path; Path({str(marker)!r}).touch()"], output)
            self.assertFalse(marker.exists())

    def test_teleop_exit_flushes_collector(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            flushed = output / "flushed"
            collector = (
                "import signal,time\nfrom pathlib import Path\n"
                "def stop(*_):\n"
                f" Path({str(flushed)!r}).touch()\n raise SystemExit(0)\n"
                "signal.signal(signal.SIGINT,stop)\n"
                "print('[collect_camera_data] Ready | fake',flush=True)\n"
                "while True: time.sleep(.01)\n"
            )
            terminal = io.StringIO()
            with redirect_stdout(terminal):
                result = launcher.supervise([sys.executable, "-u", "-c", collector],
                                            [sys.executable, "-c", "print('PAUSED'); raise SystemExit(3)"], output)
            self.assertEqual(result, 3)
            self.assertTrue(flushed.exists())
            self.assertIn("PAUSED", (output / "teleop.log").read_text())
            self.assertIn("PAUSED", terminal.getvalue())
            self.assertNotIn("[collect_camera_data]", terminal.getvalue())
            self.assertIn("[collect_camera_data] Ready", (output / "collector.log").read_text())

    def test_collector_loss_interrupts_teleop(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            started = output / "started"
            stopped = output / "stopped"
            collector = (
                "import time\nfrom pathlib import Path\n"
                "print('[collect_camera_data] Ready | fake',flush=True)\n"
                f"while not Path({str(started)!r}).exists(): time.sleep(.01)\n"
            )
            teleop = (
                "import signal,time\nfrom pathlib import Path\n"
                "def stop(*_):\n"
                f" Path({str(stopped)!r}).touch()\n raise SystemExit(0)\n"
                "signal.signal(signal.SIGINT,stop)\n"
                f"Path({str(started)!r}).touch()\n"
                "while True: time.sleep(.01)\n"
            )
            with self.assertRaisesRegex(RuntimeError, "采集器意外退出"):
                launcher.supervise([sys.executable, "-u", "-c", collector],
                                    [sys.executable, "-c", teleop], output)
            self.assertTrue(stopped.exists())

    def test_check_does_not_open_hardware_or_create_output(self):
        with patch.object(sys, "argv", ["run-60hz-test.py", "--check"]), \
                patch.object(launcher, "device_owners") as owners, \
                patch.object(launcher, "ensure_touch") as touch, \
                patch.object(launcher, "supervise") as run:
            self.assertEqual(launcher.main(), 0)
            owners.assert_not_called()
            touch.assert_not_called()
            run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
