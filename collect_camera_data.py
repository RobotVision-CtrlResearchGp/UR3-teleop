#!/usr/bin/env python3
"""Standalone configurable RGB-only RealSense camera & aligned teleop data collector.

Decoupled from teleop_v2 (zero imports from teleop_v2 or real/):
- Owns all RealSense camera configuration & RGB-only capture (no depth, no rs.align).
- Runs an independent phase-locked recording loop (or --sync-mode camera).
- Receives 125 Hz teleop/arm/gripper state over loopback UDP (127.0.0.1:18765) from teleop_v2.py.
- Automatically mirrors teleop ARMED/PAUSED episode boundaries (--trigger teleop) or records
  continuously standalone (--trigger always).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import Any

import numpy as np

from camera_episode_review import write_status

ROOT = Path(__file__).resolve().parent
DEFAULT_CONFIG_PATH = ROOT / "config" / "camera_collection.json"


@dataclass(frozen=True)
class CameraSpec:
    name: str
    serial: str
    width: int = 640
    height: int = 480
    fps: int = 60
    camera_type: str = "realsense"

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> "CameraSpec":
        ctype = str(raw.get("type", "realsense")).strip().lower()
        if ctype != "realsense":
            raise ValueError(f"Unsupported camera type {ctype!r}; expected 'realsense'")
        name = str(raw.get("name", "")).strip()
        serial = str(raw.get("serial", "")).strip()
        if not name or not serial:
            raise ValueError(f"Camera config requires non-empty name and serial, got {raw!r}")
        width = int(raw.get("width", 640))
        height = int(raw.get("height", 480))
        fps = int(raw.get("fps", 60))
        if width <= 0 or height <= 0 or fps <= 0:
            raise ValueError(f"Camera width/height/fps must be positive, got {width}x{height}@{fps}")
        return cls(name=name, serial=serial, width=width, height=height, fps=fps, camera_type=ctype)

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "type": self.camera_type,
            "serial": self.serial,
            "width": self.width,
            "height": self.height,
            "fps": self.fps,
            "color_format": "BGR8",
            "depth_enabled": False,
        }


@dataclass(frozen=True)
class FramePacket:
    name: str
    color: np.ndarray
    source_unix: float
    recv_monotonic: float
    seq: int
    hw_timestamp_ms: float | None = None


class RealSenseRgbStream:
    """RGB-only pyrealsense2 capture stream (no depth stream, no rs.align CPU overhead)."""

    def __init__(self, spec: CameraSpec) -> None:
        self.spec = spec
        self.model: str = "RealSense"
        self.usb_type: str = "unknown"
        self._pipeline: Any = None
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._new_frame = threading.Event()
        self._lock = threading.Lock()
        self._latest: FramePacket | None = None
        self._seq: int = 0
        self._error: str | None = None
        self._thread: threading.Thread | None = None

    @property
    def name(self) -> str:
        return self.spec.name

    @property
    def new_frame_event(self) -> threading.Event:
        return self._new_frame

    def check_error(self) -> str | None:
        with self._lock:
            return self._error

    def latest(self) -> FramePacket | None:
        with self._lock:
            return self._latest

    def metadata(self) -> dict[str, Any]:
        return {
            **self.spec.to_dict(),
            "model": self.model,
            "usb_type": self.usb_type,
        }

    def start(self, ready_timeout_s: float = 5.0) -> None:
        import pyrealsense2 as rs

        ctx = rs.context()
        matched_dev = None
        for dev in ctx.query_devices():
            if dev.get_info(rs.camera_info.serial_number) == self.spec.serial:
                matched_dev = dev
                break
        if matched_dev is None:
            raise RuntimeError(f"Camera {self.spec.name}: RealSense serial {self.spec.serial} not found")

        self.model = matched_dev.get_info(rs.camera_info.name)
        if matched_dev.supports(rs.camera_info.usb_type_descriptor):
            self.usb_type = matched_dev.get_info(rs.camera_info.usb_type_descriptor)

        supported_rgb: set[tuple[int, int, int]] = set()
        for sensor in matched_dev.query_sensors():
            for p in sensor.get_stream_profiles():
                if p.stream_type() == rs.stream.color and p.format() == rs.format.bgr8:
                    vp = p.as_video_stream_profile()
                    supported_rgb.add((vp.width(), vp.height(), vp.fps()))
        req = (self.spec.width, self.spec.height, self.spec.fps)
        if supported_rgb and req not in supported_rgb:
            at_fps = sorted((w, h) for (w, h, f) in supported_rgb if f == self.spec.fps)
            hint = (
                f"supported BGR8@{self.spec.fps}fps resolutions on usb={self.usb_type}: {at_fps}"
                if at_fps
                else f"supported BGR8 profiles on usb={self.usb_type}: {sorted(supported_rgb)}"
            )
            raise RuntimeError(
                f"Camera {self.spec.name} ({self.model} serial={self.spec.serial}, usb={self.usb_type}) "
                f"does not support BGR8 {self.spec.width}x{self.spec.height}@{self.spec.fps}fps "
                f"({hint}; plug into a USB 3.0+ port/cable for 640x480@60fps)."
            )

        pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_device(self.spec.serial)
        cfg.enable_stream(rs.stream.color, self.spec.width, self.spec.height, rs.format.bgr8, self.spec.fps)
        pipeline.start(cfg)
        self._pipeline = pipeline

        self._stop.clear()
        self._ready.clear()
        self._thread = threading.Thread(
            target=self._capture_loop, name=f"rs_rgb_{self.spec.name}", daemon=True
        )
        self._thread.start()
        if not self._ready.wait(timeout=ready_timeout_s):
            err = self.check_error() or f"timed out waiting for first frame after {ready_timeout_s:.1f}s"
            self.stop()
            raise RuntimeError(f"Camera {self.spec.name}: {err}")

    def _capture_loop(self) -> None:
        while not self._stop.is_set():
            try:
                frames = self._pipeline.wait_for_frames(1000)
                color_frame = frames.get_color_frame()
                if not color_frame:
                    continue
                recv_m = time.monotonic()
                src_w = time.time()
                hw_ms = float(color_frame.get_timestamp())
                arr = np.asanyarray(color_frame.get_data()).copy()
                arr.setflags(write=False)
                with self._lock:
                    self._seq += 1
                    self._latest = FramePacket(
                        name=self.spec.name,
                        color=arr,
                        source_unix=src_w,
                        recv_monotonic=recv_m,
                        seq=self._seq,
                        hw_timestamp_ms=hw_ms,
                    )
                self._ready.set()
                self._new_frame.set()
            except Exception as exc:
                if not self._stop.is_set():
                    with self._lock:
                        self._error = f"capture error: {type(exc).__name__}: {exc}"
                    return

    def stop(self) -> None:
        self._stop.set()
        self._new_frame.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._pipeline is not None:
            try:
                self._pipeline.stop()
            except Exception:
                pass
            self._pipeline = None


class FakeRgbStream:
    """Synthetic 60 Hz RGB stream for offline self-tests (zero hardware)."""

    def __init__(self, spec: CameraSpec) -> None:
        self.spec = spec
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._new_frame = threading.Event()
        self._lock = threading.Lock()
        self._latest: FramePacket | None = None
        self._seq: int = 0
        self._thread: threading.Thread | None = None

    @property
    def name(self) -> str:
        return self.spec.name

    @property
    def new_frame_event(self) -> threading.Event:
        return self._new_frame

    def check_error(self) -> str | None:
        return None

    def latest(self) -> FramePacket | None:
        with self._lock:
            return self._latest

    def metadata(self) -> dict[str, Any]:
        return {**self.spec.to_dict(), "model": "FakeRgbCamera", "usb_type": "synthetic"}

    def start(self, ready_timeout_s: float = 2.0) -> None:
        self._stop.clear()
        self._ready.clear()
        self._thread = threading.Thread(
            target=self._run, name=f"fake_rgb_{self.spec.name}", daemon=True
        )
        self._thread.start()
        if not self._ready.wait(timeout=ready_timeout_s):
            self.stop()
            raise RuntimeError(f"FakeRgbStream {self.spec.name} did not produce a frame")

    def _run(self) -> None:
        period = 1.0 / float(self.spec.fps)
        next_t = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            arr = np.full((self.spec.height, self.spec.width, 3), self._seq % 256, dtype=np.uint8)
            arr.setflags(write=False)
            with self._lock:
                self._seq += 1
                self._latest = FramePacket(
                    name=self.spec.name,
                    color=arr,
                    source_unix=time.time(),
                    recv_monotonic=now,
                    seq=self._seq,
                )
            self._ready.set()
            self._new_frame.set()
            next_t += period
            sleep_s = next_t - time.monotonic()
            if sleep_s > 0.0:
                self._stop.wait(sleep_s)
            elif sleep_s < -2.0 * period:
                next_t = time.monotonic()

    def stop(self) -> None:
        self._stop.set()
        self._new_frame.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None


class TeleopUdpReceiver:
    """Non-blocking loopback UDP receiver for 125 Hz teleop_v2 state packets."""

    def __init__(self, host: str = "127.0.0.1", port: int = 18765) -> None:
        self.host = host
        self.port = int(port)
        self._lock = threading.Lock()
        self._latest: dict[str, Any] | None = None
        self._latest_recv_m: float = -math.inf
        self._packets: int = 0
        self._stop = threading.Event()
        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> int:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((self.host, self.port))
        sock.settimeout(0.1)
        self._sock = sock
        self.port = int(sock.getsockname()[1])
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="teleop_udp_rx", daemon=True)
        self._thread.start()
        return self.port

    def _run(self) -> None:
        assert self._sock is not None
        while not self._stop.is_set():
            try:
                raw, _ = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                if self._stop.is_set():
                    return
                continue
            recv_m = time.monotonic()
            try:
                msg = json.loads(raw.decode("utf-8"))
                if not isinstance(msg, dict):
                    continue
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            with self._lock:
                self._latest = msg
                self._latest_recv_m = recv_m
                self._packets += 1

    def snapshot(self) -> tuple[dict[str, Any] | None, float, int]:
        with self._lock:
            return self._latest, self._latest_recv_m, self._packets

    def close(self) -> None:
        self._stop.set()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        self._sock = None


class AsyncEpisodeWriter:
    """Dedicated background writer sustaining 60 Hz RGB + telemetry.jsonl writes."""

    def __init__(
        self,
        output_dir: Path,
        *,
        image_format: str = "npy",
        jpeg_quality: int = 90,
        maxsize: int = 512,
        review_required: bool = False,
    ) -> None:
        if image_format not in ("npy", "jpg"):
            raise ValueError("image_format must be 'npy' or 'jpg'")
        self.output_dir = Path(output_dir)
        self.image_format = image_format
        self.jpeg_quality = int(jpeg_quality)
        self.review_required = bool(review_required)
        self._queue: queue.Queue[dict[str, Any] | None] = queue.Queue(maxsize=max(16, int(maxsize)))
        self._lock = threading.Lock()
        self._error: str | None = None
        self._enqueued: int = 0
        self._written: int = 0
        self._streams: dict[int, Any] = {}
        self._ep_dirs: dict[int, Path] = {}
        self._ep_counts: dict[int, int] = {}
        self._finished_eps: set[int] = set()
        self._thread = threading.Thread(target=self._run, name="camera_collector_writer", daemon=True)
        self._thread.start()

    def check_error(self) -> str | None:
        with self._lock:
            return self._error

    def stats(self) -> dict[str, int]:
        with self._lock:
            return {
                "enqueued": self._enqueued,
                "written": self._written,
                "queue_depth": self._queue.qsize(),
            }

    def start_episode(self, ep: int, metadata: dict[str, Any]) -> None:
        parent = self.output_dir / "pending" if self.review_required else self.output_dir
        ep_dir = parent / f"episode_{ep}"
        ep_dir.mkdir(parents=True, exist_ok=True)
        with self._lock:
            self._ep_dirs[ep] = ep_dir
        write_status(ep_dir, {"episode": ep, "state": "recording", "frames": 0})
        (ep_dir / "episode_meta.json").write_text(
            json.dumps({"episode": ep, **metadata}, indent=2), encoding="utf-8"
        )

    def enqueue_nowait(self, item: dict[str, Any]) -> None:
        err = self.check_error()
        if err is not None:
            raise RuntimeError(err)
        try:
            self._queue.put_nowait(item)
            with self._lock:
                self._enqueued += 1
        except queue.Full:
            msg = f"Writer queue full (maxsize={self._queue.maxsize}); refusing silent drop"
            with self._lock:
                if self._error is None:
                    self._error = msg
            raise RuntimeError(msg)

    def finish_episode_nowait(self, episode: int, reason: str) -> None:
        """Queue a write barrier after the last frame; reviewers only see its completed result."""
        error = self.check_error()
        if error is not None:
            raise RuntimeError(error)
        try:
            self._queue.put_nowait({"_finish_episode": episode, "reason": reason})
        except queue.Full as exc:
            raise RuntimeError("Writer queue full while finishing episode; data retained for recovery") from exc

    def _finish_episode(self, episode: int, reason: str) -> None:
        if episode in self._finished_eps:
            return
        stream = self._streams.pop(episode, None)
        if stream is not None:
            stream.flush()
            stream.close()
        write_status(self._ep_dirs[episode], {
            "episode": episode,
            "state": "pending" if self.review_required else "kept",
            "frames": self._ep_counts.get(episode, 0),
            "finished_unix": time.time(),
            "finish_reason": reason,
        })
        self._finished_eps.add(episode)
        if self.review_required:
            print(f"  [REVIEW] episode_{episode} 写盘完成，等待“保留 / 丢弃”确认", flush=True)

    def _save_color(self, path: Path, bgr: np.ndarray) -> None:
        if self.image_format == "npy":
            np.save(str(path), bgr)
            return
        try:
            import cv2

            ok = cv2.imwrite(str(path), bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if not ok:
                raise OSError(f"cv2.imwrite failed for {path}")
        except ImportError:
            from PIL import Image

            Image.fromarray(bgr[:, :, ::-1]).save(str(path), format="JPEG", quality=self.jpeg_quality)

    def _run(self) -> None:
        ext = "npy" if self.image_format == "npy" else "jpg"
        try:
            while True:
                item = self._queue.get()
                if item is None:
                    for episode in list(self._ep_dirs):
                        self._finish_episode(episode, "collector_exit")
                    break
                if "_finish_episode" in item:
                    self._finish_episode(int(item["_finish_episode"]), str(item["reason"]))
                    continue
                ep = int(item["episode"])
                if ep in self._finished_eps:
                    raise RuntimeError(f"Cannot append to completed episode_{ep}")
                frame = int(item["frame"])
                with self._lock:
                    ep_dir = self._ep_dirs.get(ep)
                if ep_dir is None:
                    raise RuntimeError(f"episode_{ep} must be started before enqueue")

                cam_packets: dict[str, FramePacket] = item["camera_packets"]
                cam_meta: dict[str, dict[str, Any]] = {}
                rec_m = float(item["record_monotonic"])
                for cname, pkt in cam_packets.items():
                    cdir = ep_dir / "cameras" / cname
                    cdir.mkdir(parents=True, exist_ok=True)
                    cpath = cdir / f"{frame:06d}_color.{ext}"
                    self._save_color(cpath, pkt.color)
                    cam_meta[cname] = {
                        "source_unix": pkt.source_unix,
                        "recv_monotonic": pkt.recv_monotonic,
                        "hw_timestamp_ms": pkt.hw_timestamp_ms,
                        "seq": pkt.seq,
                        "age_s": rec_m - pkt.recv_monotonic,
                        "color_file": str(cpath.relative_to(ep_dir)),
                        "depth_file": None,
                    }

                row = {k: v for k, v in item.items() if k != "camera_packets"}
                row["cameras"] = cam_meta

                stream = self._streams.get(ep)
                if stream is None:
                    stream = (ep_dir / "telemetry.jsonl").open("a", encoding="utf-8", buffering=65536)
                    self._streams[ep] = stream
                stream.write(json.dumps(row, separators=(",", ":")) + "\n")
                self._ep_counts[ep] = self._ep_counts.get(ep, 0) + 1
                with self._lock:
                    self._written += 1
        except BaseException as exc:
            with self._lock:
                if self._error is None:
                    self._error = f"Writer failed: {type(exc).__name__}: {exc}"
        finally:
            for stream in self._streams.values():
                try:
                    stream.flush()
                    stream.close()
                except Exception as exc:
                    with self._lock:
                        if self._error is None:
                            self._error = f"Writer close failed: {type(exc).__name__}: {exc}"
            self._streams.clear()

    def close(self, timeout_s: float = 10.0) -> None:
        if self._thread.is_alive():
            self._queue.put(None)
            self._thread.join(timeout=timeout_s)
        if self._thread.is_alive():
            raise TimeoutError(f"Writer thread did not finish flushing within {timeout_s:.1f}s")
        err = self.check_error()
        if err is not None:
            raise RuntimeError(err)


def _pct(vals: list[float], pct: float) -> float:
    if not vals:
        return 0.0
    ordered = sorted(vals)
    idx = min(len(ordered) - 1, max(0, int(math.ceil((pct / 100.0) * len(ordered))) - 1))
    return float(ordered[idx])


def load_collection_config(path: Path | None) -> dict[str, Any]:
    cfg: dict[str, Any] = {
        "record_hz": 60.0,
        "sync_mode": "timer",
        "image_format": "npy",
        "jpeg_quality": 90,
        "queue_maxsize": 512,
        "teleop_udp_host": "127.0.0.1",
        "teleop_udp_port": 18765,
        "teleop_stale_s": 0.30,
        "camera_stale_s": 0.30,
        "output_root": ".runtime/camera-collection/runs",
        "cameras": [],
    }
    if path is not None and path.exists():
        loaded = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(loaded, dict):
            raise ValueError(f"Config {path} must be a JSON object")
        cfg.update(loaded)
    return cfg


def run_collection(
    *,
    camera_specs: list[CameraSpec],
    output_root: Path,
    record_hz: float = 60.0,
    sync_mode: str = "timer",
    trigger: str = "teleop",
    image_format: str = "npy",
    jpeg_quality: int = 90,
    queue_maxsize: int = 512,
    teleop_udp_host: str = "127.0.0.1",
    teleop_udp_port: int = 18765,
    teleop_stale_s: float = 0.30,
    camera_stale_s: float = 0.30,
    duration_s: float | None = None,
    use_fake_cameras: bool = False,
    local_preview: bool = False,
    preview_fps: float = 30.0,
    review_episodes: bool = False,
    review_ui: bool = True,
) -> dict[str, Any]:
    if not camera_specs:
        raise ValueError("At least one camera must be configured")
    if not math.isfinite(record_hz) or not 0.0 < float(record_hz) <= 125.0:
        raise ValueError(f"record_hz must be in (0, 125], got {record_hz}")
    if sync_mode not in ("timer", "camera"):
        raise ValueError("sync_mode must be 'timer' or 'camera'")
    if trigger not in ("teleop", "always"):
        raise ValueError("trigger must be 'teleop' or 'always'")

    run_dir = Path(output_root) / ("collect-" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    run_dir.mkdir(parents=True, exist_ok=False)

    streams: list[RealSenseRgbStream | FakeRgbStream] = [
        FakeRgbStream(spec) if use_fake_cameras else RealSenseRgbStream(spec) for spec in camera_specs
    ]
    udp_rx: TeleopUdpReceiver | None = (
        TeleopUdpReceiver(teleop_udp_host, teleop_udp_port) if teleop_udp_port > 0 else None
    )
    writer = AsyncEpisodeWriter(
        run_dir,
        image_format=image_format,
        jpeg_quality=jpeg_quality,
        maxsize=queue_maxsize,
        review_required=review_episodes,
    )

    stop_ev = threading.Event()
    prev_sigint = signal.getsignal(signal.SIGINT)
    prev_sigterm = signal.getsignal(signal.SIGTERM)
    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGINT, lambda *_: stop_ev.set())
        signal.signal(signal.SIGTERM, lambda *_: stop_ev.set())

    cleanup_errors: list[str] = []
    record_dts: list[float] = []
    cam_ages: list[float] = []
    teleop_ages: list[float] = []
    unique_cam_seqs: dict[str, set[int]] = {s.name: set() for s in streams}
    total_frames = 0
    episodes_recorded = 0
    bound_udp_port = teleop_udp_port
    preview = None

    try:
        for stream in streams:
            stream.start()
        if udp_rx is not None:
            bound_udp_port = udp_rx.start()

        (run_dir / "config.json").write_text(
            json.dumps(
                {
                    "record_hz": float(record_hz),
                    "sync_mode": sync_mode,
                    "trigger": trigger,
                    "image_format": image_format,
                    "jpeg_quality": int(jpeg_quality),
                    "queue_maxsize": int(queue_maxsize),
                    "local_preview": bool(local_preview),
                    "preview_fps": float(preview_fps),
                    "review_episodes": bool(review_episodes),
                    "teleop_udp": f"{teleop_udp_host}:{bound_udp_port}" if udp_rx is not None else None,
                    "teleop_stale_s": float(teleop_stale_s),
                    "camera_stale_s": float(camera_stale_s),
                    "cameras": [s.metadata() for s in streams],
                },
                indent=2,
            ),
            encoding="utf-8",
        )
        if review_episodes and review_ui:
            ready_file = run_dir / ".review-ui-ready"
            with (run_dir / "review-window.log").open("a", encoding="utf-8") as review_log:
                review_process = subprocess.Popen(
                    [sys.executable, str(ROOT / "camera_episode_review.py"), str(run_dir),
                     "--ready-file", str(ready_file)], stdin=subprocess.DEVNULL,
                    stdout=review_log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + 8
            while not ready_file.exists():
                if review_process.poll() is not None or time.monotonic() >= deadline:
                    if review_process.poll() is None:
                        review_process.terminate()
                    review_process.wait(timeout=3)
                    raise RuntimeError("Episode review window could not open; data remains preserved")
                if stop_ev.wait(.05):
                    break
        if local_preview:
            from camera_collection_preview import CameraCollectionPreview

            preview = CameraCollectionPreview(streams, fps=preview_fps)
            preview.start()
        print(
            f"[collect_camera_data] Ready | record_hz={record_hz:g} ({sync_mode}) | trigger={trigger} | "
            f"format={image_format} | udp={teleop_udp_host}:{bound_udp_port if udp_rx else 0} | "
            f"cameras={[(s.spec.name, f'{s.spec.width}x{s.spec.height}@{s.spec.fps}fps', getattr(s, 'usb_type', '')) for s in streams]}",
            flush=True,
        )
        print(f"  Output: {run_dir} (press Ctrl+C to stop cleanly)", flush=True)

        period_s = 1.0 / float(record_hz)
        started_m = time.monotonic()
        next_tick = started_m
        last_status_m = started_m
        last_rec_m: float | None = None

        active_key: tuple[int, int] | None = None
        local_ep = -1
        ep_frame = 0
        primary_ev = streams[0].new_frame_event

        while not stop_ev.is_set():
            if duration_s is not None and (time.monotonic() - started_m) >= float(duration_s):
                break

            if sync_mode == "camera":
                if not primary_ev.wait(timeout=0.05):
                    continue
                primary_ev.clear()
                now_m = time.monotonic()
            else:
                now_m = time.monotonic()
                wait_s = next_tick - now_m
                if wait_s > 0.0:
                    stop_ev.wait(wait_s)
                    if stop_ev.is_set():
                        break
                    now_m = time.monotonic()
                next_tick += period_s
                if now_m - next_tick > 2.0 * period_s:
                    next_tick = now_m + period_s

            # Check camera & writer health.
            for stream in streams:
                cerr = stream.check_error()
                if cerr is not None:
                    raise RuntimeError(f"Camera {stream.name} failed: {cerr}")
            werr = writer.check_error()
            if werr is not None:
                raise RuntimeError(werr)

            now_w = time.time()
            teleop_msg: dict[str, Any] | None = None
            teleop_age_s: float | None = None
            if udp_rx is not None:
                tmsg, trecv_m, _ = udp_rx.snapshot()
                if tmsg is not None and 0.0 <= (now_m - trecv_m) < float(teleop_stale_s):
                    teleop_msg = tmsg
                    teleop_age_s = now_m - trecv_m

            should_record = False
            desired_key: tuple[int, int] | None = None
            if trigger == "always":
                should_record = True
                desired_key = (0, 0)
            else:
                if teleop_msg is not None and teleop_msg.get("state") == "ARMED":
                    should_record = True
                    desired_key = (int(teleop_msg.get("episode", 0)), int(teleop_msg.get("epoch", 0)))

            if not should_record:
                if active_key is not None:
                    writer.finish_episode_nowait(local_ep, "teleop_paused_or_unavailable")
                    print(
                        f"  [collect_camera_data] Episode {local_ep} finished ({ep_frame} frames); waiting for next ARMED...",
                        flush=True,
                    )
                    active_key = None
                    last_rec_m = None
                if now_m - last_status_m >= 2.0:
                    last_status_m = now_m
                    st_name = teleop_msg.get("state") if teleop_msg else "no_teleop_udp"
                    print(
                        f"  [IDLE] teleop={st_name} | total_frames={total_frames} | q={writer.stats()['queue_depth']}",
                        flush=True,
                    )
                continue

            # Snapshot fresh RGB packets from all configured cameras.
            cam_packets: dict[str, FramePacket] = {}
            for stream in streams:
                pkt = stream.latest()
                if pkt is None or (now_m - pkt.recv_monotonic) >= float(camera_stale_s):
                    raise RuntimeError(f"Camera {stream.name} frame stale (> {camera_stale_s:.2f}s)")
                cam_packets[stream.name] = pkt
                unique_cam_seqs[stream.name].add(pkt.seq)
                cam_ages.append(now_m - pkt.recv_monotonic)

            if desired_key != active_key:
                if active_key is not None:
                    writer.finish_episode_nowait(local_ep, "next_teleop_episode")
                local_ep += 1
                ep_frame = 0
                episodes_recorded += 1
                active_key = desired_key
                last_rec_m = None
                writer.start_episode(
                    local_ep,
                    {
                        "started_unix": now_w,
                        "record_hz": float(record_hz),
                        "sync_mode": sync_mode,
                        "trigger": trigger,
                        "teleop_episode": desired_key[0] if desired_key else None,
                        "teleop_epoch": desired_key[1] if desired_key else None,
                        "cameras": [s.metadata() for s in streams],
                    },
                )
                print(
                    f"  [RECORDING] Started episode_{local_ep} (teleop_key={desired_key}) @ {record_hz:g} Hz",
                    flush=True,
                )

            if last_rec_m is not None:
                record_dts.append(now_m - last_rec_m)
            last_rec_m = now_m

            record: dict[str, Any] = {
                "episode": local_ep,
                "frame": ep_frame,
                "record_unix": now_w,
                "record_monotonic": now_m,
                "teleop_age_s": teleop_age_s,
                "camera_packets": cam_packets,
            }
            if teleop_msg is not None:
                if teleop_age_s is not None:
                    teleop_ages.append(teleop_age_s)
                for key in (
                    "episode",
                    "epoch",
                    "tick",
                    "arm_source_unix",
                    "touch_source_unix",
                    "target_pose",
                    "target_q",
                    "committed_q",
                    "actual_q",
                    "actual_qd",
                    "tracking_gap_rad",
                    "planned_v",
                    "planned_a",
                    "speed_scaling",
                    "orientation_locked",
                    "clutch_engaged",
                    "gripper_actual",
                    "gripper_requested",
                    "gripper_object_status",
                    "gripper_motor_current_ma",
                    "gripper_observed_unix",
                ):
                    if key in teleop_msg:
                        dest_key = "teleop_episode" if key == "episode" else key
                        record[dest_key] = teleop_msg[key]

            writer.enqueue_nowait(record)
            ep_frame += 1
            total_frames += 1

            if now_m - last_status_m >= 1.0:
                last_status_m = now_m
                recent_dt = record_dts[-60:]
                eff_hz = (1.0 / (sum(recent_dt) / len(recent_dt))) if recent_dt else 0.0
                c_age_ms = (now_m - cam_packets[streams[0].name].recv_monotonic) * 1000.0
                t_age_ms = teleop_age_s * 1000.0 if teleop_age_s is not None else -1.0
                st = writer.stats()
                print(
                    f"  [REC ep={local_ep}] frames={ep_frame} eff_hz={eff_hz:.1f} "
                    f"cam_age={c_age_ms:.1f}ms teleop_age={t_age_ms:.1f}ms q={st['queue_depth']}",
                    flush=True,
                )
    finally:
        if threading.current_thread() is threading.main_thread():
            signal.signal(signal.SIGINT, prev_sigint)
            signal.signal(signal.SIGTERM, prev_sigterm)
        if preview is not None:
            try:
                preview.close()
            except Exception as exc:
                cleanup_errors.append(f"preview.close: {type(exc).__name__}: {exc}")
        for stream in streams:
            try:
                stream.stop()
            except Exception as exc:
                cleanup_errors.append(f"camera({stream.name}).stop: {type(exc).__name__}: {exc}")
        if udp_rx is not None:
            try:
                udp_rx.close()
            except Exception as exc:
                cleanup_errors.append(f"udp_rx.close: {type(exc).__name__}: {exc}")
        try:
            writer.close(timeout_s=15.0)
        except Exception as exc:
            cleanup_errors.append(f"writer.close: {type(exc).__name__}: {exc}")

    mean_dt = (sum(record_dts) / len(record_dts)) if record_dts else 0.0
    summary = {
        "output_dir": str(run_dir),
        "target_record_hz": float(record_hz),
        "effective_record_hz": (1.0 / mean_dt) if mean_dt > 0.0 else 0.0,
        "sync_mode": sync_mode,
        "trigger": trigger,
        "image_format": image_format,
        "review_required": bool(review_episodes),
        "episodes_recorded": episodes_recorded,
        "total_frames": total_frames,
        "writer_stats": writer.stats(),
        "unique_camera_frames": {k: len(v) for k, v in unique_cam_seqs.items()},
        "record_dt_ms": {
            "mean": mean_dt * 1000.0,
            "p95": _pct(record_dts, 95.0) * 1000.0,
            "max": max(record_dts, default=0.0) * 1000.0,
        },
        "camera_age_ms": {
            "mean": (sum(cam_ages) / len(cam_ages)) * 1000.0 if cam_ages else 0.0,
            "p95": _pct(cam_ages, 95.0) * 1000.0,
            "max": max(cam_ages, default=0.0) * 1000.0,
        },
        "teleop_age_ms": {
            "mean": (sum(teleop_ages) / len(teleop_ages)) * 1000.0 if teleop_ages else 0.0,
            "p95": _pct(teleop_ages, 95.0) * 1000.0,
            "max": max(teleop_ages, default=0.0) * 1000.0,
        },
        "cleanup_errors": cleanup_errors,
    }
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Standalone RGB-only RealSense camera & aligned teleop data collector "
            "(fully decoupled from teleop_v2)."
        )
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_CONFIG_PATH,
        help=f"Camera collection JSON config (default: {DEFAULT_CONFIG_PATH}).",
    )
    parser.add_argument(
        "--camera",
        action="append",
        default=None,
        help="Override config cameras with TYPE:SERIAL (repeatable, e.g. --camera realsense:922612070843).",
    )
    parser.add_argument("--width", type=int, default=None, help="Override RGB width (default from config: 640).")
    parser.add_argument("--height", type=int, default=None, help="Override RGB height (default from config: 480).")
    parser.add_argument("--fps", type=int, default=None, help="Override RealSense RGB fps (default from config: 60).")
    parser.add_argument("--record-hz", type=float, default=None, help="Software recording cadence Hz (default: 60.0).")
    parser.add_argument(
        "--sync-mode",
        choices=("timer", "camera"),
        default=None,
        help="timer=fixed software recording pacer (default); camera=triggered on each primary camera frame.",
    )
    parser.add_argument(
        "--trigger",
        choices=("teleop", "always"),
        default="teleop",
        help="teleop=record automatically while teleop_v2 is ARMED (default); always=record continuously.",
    )
    parser.add_argument(
        "--image-format",
        choices=("npy", "jpg"),
        default=None,
        help="Color frame disk format: npy (raw BGR8, default) or jpg (lightweight).",
    )
    parser.add_argument("--teleop-udp-port", type=int, default=None, help="Loopback UDP port for teleop_v2 state (default: 18765).")
    parser.add_argument("--duration-s", type=float, default=None, help="Optional max collection duration in seconds.")
    parser.add_argument("--output-root", type=Path, default=None, help="Override output directory.")
    parser.add_argument("--selftest", action="store_true", help="Run a 1 s offline 60 Hz fake-camera self-test.")
    parser.add_argument("--local-preview", action="store_true",
                        help="Show a read-only native camera window, including while teleop is PAUSED.")
    parser.add_argument("--preview-fps", type=float, default=30.0,
                        help="Local preview target rate in (0, 60] fps (default: 30); recording rate is independent.")
    parser.add_argument("--review-episodes", action="store_true",
                        help="Require keep/discard confirmation in an independent native review window.")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if not 0 < args.preview_fps <= 60:
        parser.error("--preview-fps must be in (0, 60]")
    cfg = load_collection_config(args.config if args.config.exists() else None)

    record_hz = float(args.record_hz if args.record_hz is not None else cfg["record_hz"])
    sync_mode = str(args.sync_mode if args.sync_mode is not None else cfg["sync_mode"])
    image_format = str(args.image_format if args.image_format is not None else cfg["image_format"])
    udp_port = int(args.teleop_udp_port if args.teleop_udp_port is not None else cfg["teleop_udp_port"])
    output_root = Path(args.output_root if args.output_root is not None else cfg["output_root"])
    if not output_root.is_absolute():
        output_root = ROOT / output_root

    if args.selftest:
        specs = [CameraSpec(name="camera_0", serial="synthetic", width=64, height=48, fps=60)]
        summary = run_collection(
            camera_specs=specs,
            output_root=output_root,
            record_hz=record_hz,
            sync_mode=sync_mode,
            trigger="always",
            image_format=image_format,
            teleop_udp_port=0,
            duration_s=args.duration_s or 1.0,
            use_fake_cameras=True,
            local_preview=args.local_preview,
            preview_fps=args.preview_fps,
            review_episodes=args.review_episodes,
        )
        print(json.dumps(summary, indent=2), flush=True)
        return 0 if not summary["cleanup_errors"] and summary["total_frames"] > 0 else 1

    if args.camera:
        specs = []
        for idx, item in enumerate(args.camera):
            ctype, sep, serial = item.strip().partition(":")
            if not sep or not serial:
                parser.error(f"--camera must be TYPE:SERIAL, got {item!r}")
            specs.append(
                CameraSpec(
                    name=f"camera_{idx}",
                    camera_type=ctype.strip().lower(),
                    serial=serial.strip(),
                    width=int(args.width or 640),
                    height=int(args.height or 480),
                    fps=int(args.fps or 60),
                )
            )
    else:
        specs = []
        for raw_cam in cfg.get("cameras", []):
            spec = CameraSpec.from_dict(raw_cam)
            specs.append(
                CameraSpec(
                    name=spec.name,
                    camera_type=spec.camera_type,
                    serial=spec.serial,
                    width=int(args.width if args.width is not None else spec.width),
                    height=int(args.height if args.height is not None else spec.height),
                    fps=int(args.fps if args.fps is not None else spec.fps),
                )
            )

    try:
        summary = run_collection(
            camera_specs=specs,
            output_root=output_root,
            record_hz=record_hz,
            sync_mode=sync_mode,
            trigger=args.trigger,
            image_format=image_format,
            jpeg_quality=int(cfg.get("jpeg_quality", 90)),
            queue_maxsize=int(cfg.get("queue_maxsize", 512)),
            teleop_udp_host=str(cfg.get("teleop_udp_host", "127.0.0.1")),
            teleop_udp_port=udp_port,
            teleop_stale_s=float(cfg.get("teleop_stale_s", 0.30)),
            camera_stale_s=float(cfg.get("camera_stale_s", 0.30)),
            duration_s=args.duration_s,
            use_fake_cameras=False,
            local_preview=args.local_preview,
            preview_fps=args.preview_fps,
            review_episodes=args.review_episodes,
        )
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        return 2
    print(json.dumps(summary, indent=2), flush=True)
    return 0 if not summary["cleanup_errors"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
