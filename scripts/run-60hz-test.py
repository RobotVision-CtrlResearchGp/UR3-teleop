#!/usr/bin/env python3
"""Supervise configured camera collection and an on-site, initially PAUSED teleop CLI."""
from __future__ import annotations

import argparse
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]


def command_plan(action: str, output: Path, image_format: str, preview_fps: float = 30.0) -> tuple[list[str], list[str]]:
    python = os.environ.get("UR3_RELEASE_PYTHON", str(ROOT / ".runtime/smooth-trial-venv/bin/python"))
    collector = [python, "-u", str(ROOT / "collect_camera_data.py"),
                 "--config", str(ROOT / "config/camera_collection.json"),
                 "--image-format", image_format,
                 "--output-root", str(output / "camera")]
    if action == "camera-test":
        collector += ["--trigger", "always", "--teleop-udp-port", "0", "--duration-s", "30"]
        return collector, []
    collector += ["--trigger", "teleop", "--teleop-udp-port", "18765", "--local-preview",
                  "--preview-fps", str(preview_fps), "--review-episodes"]
    teleop = [python, "-u", str(ROOT / "teleop_v2.py"), "--mode", "hardware",
              "--target-mode", "pose_6d", "--calibration", str(ROOT / "config/teleop_v2_calibration.json"),
              "--host", os.environ.get("UR3_ROBOT_IP", "192.168.1.120"),
              "--ballistic", "--z-scale", "1.5", "--duration-s", "30",
              "--max-velocity", "1.4", "--max-acceleration", "20.0", "--max-jerk", "250.0",
              "--lookahead-s", "0.03", "--gain", "700",
              "--gripper-port", os.environ.get("UR3_GRIPPER_SERIAL_PORT",
                  "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_AB0MLQCE-if00-port0"),
              "--gripper-speed", "50", "--gripper-force", "20",
              "--no-recording", "--state-udp-port", "18765", "--output-root", str(output / "teleop")]
    return collector, teleop


def device_owners() -> list[str]:
    owners = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            if proc.stat().st_uid != os.getuid():
                continue
            args = proc.joinpath("cmdline").read_bytes().split(b"\0")
            if any(Path(os.fsdecode(arg)).name in ("teleop_v2.py", "collect_camera_data.py")
                   for arg in args if arg):
                owners.append(f"PID {proc.name}: {os.fsdecode(b' '.join(args)).strip()}")
        except (OSError, ValueError):
            continue
    return owners


def ensure_touch() -> None:
    def active(unit: str) -> bool:
        return subprocess.run(["systemctl", "--user", "is-active", "--quiet", unit]).returncode == 0
    if active("ur3-touch-relay.service"):
        raise RuntimeError("Touch relay 仍在运行，请先停止 relay，再使用直连 Domain 73。")
    if active("ur3-collection-touch.service"):
        print("复用正在运行的 Touch 驱动。", flush=True)
        return
    command = (f"source {shlex.quote(str(ROOT / 'scripts/activate-jj.sh'))}; "
               "export ROS_DOMAIN_ID=73; exec ros2 launch omni_common omni_state.launch.py publish_rate:=250")
    subprocess.run(["systemd-run", "--user", "--collect", "--unit=ur3-collection-touch.service",
                    f"--working-directory={ROOT}", "/bin/bash", "-c", command], check=True)
    print("Touch 驱动已启动；请把手柄放回底座再拿出完成校准。", flush=True)


def stop_child(child: subprocess.Popen | None) -> None:
    if child is not None and child.poll() is None:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=25)
        except subprocess.TimeoutExpired:
            child.terminate()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
            raise RuntimeError("子程序未能在 25 秒内正常退出；请检查日志及机械臂实际状态。")


def open_camera_log(output: Path) -> None:
    """A read-only terminal follows the log; closing it never signals either device process."""
    log = output / "collector.log"
    log.touch()
    print(f"相机日志：{log}", flush=True)
    if not os.environ.get("DISPLAY") or not shutil.which("gnome-terminal"):
        print("相机更新仅写入日志文件；可在另一终端用 tail -f 查看。", flush=True)
        return
    try:
        subprocess.run(["gnome-terminal", "--window", "--title=UR3 相机采集日志（只读）", "--",
                        "tail", f"--pid={os.getpid()}", "-n", "+1", "-f", str(log)],
                       stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                       stderr=subprocess.PIPE, text=True, timeout=10, check=True)
    except (OSError, subprocess.SubprocessError) as exc:
        print(f"相机日志窗口未打开（{exc}）；日志仍保存到上述文件。", flush=True)


def supervise(collector_cmd: list[str], teleop_cmd: list[str], output: Path) -> int:
    """Only the teleop child inherits operator stdin; never pipe commands into it."""
    collector = teleop = None
    threads: list[threading.Thread] = []
    ready = threading.Event()
    interrupted = threading.Event()
    previous = {}

    def interrupt(signum, _frame):
        interrupted.set()
        # The foreground CLI owns the arm stop path. Camera flush follows its exit.
        child = teleop if teleop is not None else collector
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)

    def pump(child: subprocess.Popen, label: str, log: Path) -> None:
        assert child.stdout is not None
        with log.open("w", encoding="utf-8") as handle:
            for line in child.stdout:
                handle.write(line)
                handle.flush()
                if label != "相机":
                    print(f"[{label}] {line}", end="", flush=True)
                if label == "相机" and "[collect_camera_data] Ready |" in line:
                    ready.set()
        child.stdout.close()

    def launch(command: list[str], label: str, filename: str, *, operator: bool = False):
        child = subprocess.Popen(command, cwd=ROOT, stdin=None if operator else subprocess.DEVNULL,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                 # Parent forwards interrupts/hangups so the CLI can run its stop cleanup.
                                 # stdin remains the real operator terminal (no scripted arming input).
                                 bufsize=1, start_new_session=True)
        thread = threading.Thread(target=pump, args=(child, label, output / filename), daemon=True)
        thread.start()
        threads.append(thread)
        return child

    try:
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous[signum] = signal.signal(signum, interrupt)
        collector = launch(collector_cmd, "相机", "collector.log")
        deadline = time.monotonic() + 20
        while not ready.wait(0.1):
            if interrupted.is_set():
                return 130
            if collector.poll() is not None:
                raise RuntimeError("相机启动失败；未启动遥操作。请查看 collector.log。")
            if time.monotonic() >= deadline:
                raise RuntimeError("相机未在 20 秒内就绪；未启动遥操作。")
        if interrupted.is_set():
            return 130
        if not teleop_cmd:
            return collector.wait()
        if collector.poll() is not None:
            raise RuntimeError("相机已退出；未启动遥操作。")
        print("相机已就绪。遥操作保持 PAUSED；r 开始 / s 暂停 / q 退出，每轮上限 30 秒。", flush=True)
        teleop = launch(teleop_cmd, "遥操作", "teleop.log", operator=True)
        while teleop.poll() is None:
            if collector.poll() is not None:
                raise RuntimeError("采集器意外退出，正在通知遥操作停止。")
            time.sleep(0.1)
        return teleop.returncode
    finally:
        try:
            stop_child(teleop)
        finally:
            try:
                stop_child(collector)
            finally:
                for thread in threads:
                    thread.join(timeout=3)
                for signum, handler in previous.items():
                    signal.signal(signum, handler)
                print(f"测试日志：{output}\nTouch 驱动保持运行。", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", nargs="?", choices=("hardware", "camera-test"), default="hardware",
                        help="hardware=双进程现场测试；camera-test=仅相机实测 30 秒，不连接机械臂")
    parser.add_argument("--check", action="store_true", help="只显示启动命令，不打开设备")
    parser.add_argument("--image-format", choices=("npy", "jpg"), default="npy")
    parser.add_argument("--preview-fps", type=float, default=30.0,
                        help="相机预览目标刷新率 (0, 60]，默认 30 fps；采集频率由相机配置控制")
    args = parser.parse_args()
    if not 0 < args.preview_fps <= 60:
        parser.error("--preview-fps must be in (0, 60]")
    profile = json.loads((ROOT / "config/camera_collection.json").read_text(encoding="utf-8"))
    output_root = Path(profile["output_root"]).expanduser()
    if not output_root.is_absolute():
        output_root = ROOT / output_root
    output = output_root / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    collector_cmd, teleop_cmd = command_plan(args.action, output, args.image_format, args.preview_fps)
    if args.check:
        for command in (collector_cmd, teleop_cmd):
            if command:
                print(shlex.join(command))
        return 0
    if teleop_cmd and not sys.stdin.isatty():
        parser.error("双进程测试需要现场终端；请双击桌面图标或从终端运行。")
    lock_path = ROOT / ".runtime/60hz-test.lock"
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with lock_path.open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print("双相机采集启动器已运行，请使用现有终端。", file=sys.stderr)
            return 2
        owners = device_owners()
        if owners:
            print("检测到已有设备程序，请在原终端输入 q 正常退出后重试：\n" + "\n".join(owners), file=sys.stderr)
            return 2
        if teleop_cmd:
            ensure_touch()
        output.mkdir(parents=True)
        (output / "commands.json").write_text(json.dumps(
            {"collector": collector_cmd, "teleop": teleop_cmd}, indent=2), encoding="utf-8")
        open_camera_log(output)
        return supervise(collector_cmd, teleop_cmd, output)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
        print(f"启动/测试失败：{exc}", file=sys.stderr)
        raise SystemExit(1)
