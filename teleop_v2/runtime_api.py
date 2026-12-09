"""Optional loopback backend for future UI/consumers. No HTML and no robot SDK.

HTTP, JSON serialization and image encoding run outside the servo owner thread.
Preview uses a bounded latest-value buffer; recorder remains loss-intolerant.
"""

from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import os
from pathlib import Path
import queue
import secrets
import threading
import time
from typing import Any, Callable
from urllib.parse import parse_qs, urlsplit
import uuid

import numpy as np


class PublicationBuffer:
    """Servo producer never waits for a consumer; slow previews may skip samples."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._latest: dict[str, Any] | None = None
        self.skipped = 0

    def offer_nowait(self, record: dict[str, Any]) -> None:
        if not self._lock.acquire(blocking=False):
            self.skipped += 1
            return
        try:
            self._latest = record
        finally:
            self._lock.release()

    def latest(self) -> dict[str, Any] | None:
        with self._lock:
            return self._latest


@dataclass(frozen=True)
class ApiCommand:
    request_id: str
    action: str
    epoch: int
    submitted_monotonic: float


class RuntimeApi:
    """Bounded snapshot/SSE backend. Only capture toggles and software pause can be queued.

    The runner consumes commands on its existing owner thread. API cannot arm,
    move to ready, reset a fault, power up, or control a gripper.
    """

    def __init__(self, *, publication: PublicationBuffer, status: Callable[[], dict[str, Any]],
                 cameras: Any = None, idle_feedback: Callable[[], dict[str, Any]] | None = None,
                 camera_metadata: list[dict[str, Any]] | None = None,
                 port: int = 8765, token_file: Path, run_id: str,
                 stale_s: float = .30) -> None:
        if not 0 <= port <= 65535:
            raise ValueError("API port must be 0..65535")
        self.publication, self.status_fn = publication, status
        self.cameras, self.idle_feedback = cameras, idle_feedback
        self.camera_metadata = camera_metadata or []
        self.port, self.token_file, self.run_id, self.stale_s = port, Path(token_file), run_id, stale_s
        self.token = secrets.token_urlsafe(32)
        self.session_id = str(uuid.uuid4())
        self.commands: queue.Queue[ApiCommand] = queue.Queue(maxsize=16)
        self._lock = threading.Lock()
        self._results: OrderedDict[str, dict[str, Any]] = OrderedDict()
        self._samples: OrderedDict[int, tuple[dict[str, Any], dict[str, Any]]] = OrderedDict()
        self._seq = 0
        self._stop = threading.Event()
        self._http: ThreadingHTTPServer | None = None
        self._threads: list[threading.Thread] = []

    def submit(self, payload: dict[str, Any]) -> dict[str, Any]:
        action = payload.get("action")
        if action not in ("capture_start", "capture_stop", "pause"):
            raise ValueError("Allowed actions: capture_start, capture_stop, pause; motion start/reset is local-only")
        if payload.get("session_id") != self.session_id:
            raise ValueError("API session changed; fetch a fresh status before submitting")
        epoch = payload.get("epoch")
        if type(epoch) is not int:
            raise ValueError("epoch must be an integer from the current status")
        request_id = payload.get("request_id", str(uuid.uuid4()))
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 64:
            raise ValueError("request_id must be a 1..64 character string")
        with self._lock:
            if request_id in self._results:
                old = self._results[request_id]
                if old["action"] != action or old["epoch"] != epoch:
                    raise ValueError("request_id already used for a different command")
                return dict(old)
            result = dict(request_id=request_id, action=action, epoch=epoch, state="queued")
            self.commands.put_nowait(ApiCommand(request_id, action, epoch, time.monotonic()))
            self._results[request_id] = result
            while len(self._results) > 128:
                self._results.popitem(last=False)
            return dict(result)

    def process_commands(self, core: Any, *, ready_move: bool = False) -> bool:
        """Runner/ready-move thread only; at most 16 bounded, non-I/O actions per call."""
        pause = False
        for _ in range(16):
            try:
                cmd = self.commands.get_nowait()
            except queue.Empty:
                break
            error = None
            try:
                if time.monotonic() - cmd.submitted_monotonic > 1.0:
                    raise RuntimeError("Command expired; no automatic replay")
                if cmd.action == "pause":
                    core.request_pause("api_operator_pause")
                    pause = True
                else:
                    if ready_move or core.epoch != cmd.epoch:
                        raise RuntimeError("Control state changed or ready move active; fetch current status")
                    core.set_capture_enabled(cmd.action == "capture_start")
            except Exception as exc:
                error = f"{type(exc).__name__}: {exc}"
            with self._lock:
                if cmd.request_id in self._results:
                    self._results[cmd.request_id].update(state="rejected" if error else "applied", error=error)
        return pause

    def snapshot(self, sample: int | None = None) -> tuple[dict[str, Any], dict[str, Any]]:
        with self._lock:
            if not self._samples:
                raise LookupError("Waiting for the first sample")
            key = self._seq if sample is None else sample
            if key not in self._samples:
                raise LookupError("Sample expired; fetch a new snapshot (last 8 retained)")
            stored, refs = self._samples[key]
        doc = dict(stored)
        now_m, now_w = time.monotonic(), time.time()
        doc["backend_fresh"] = 0 <= now_w-doc["published_unix"] < self.stale_s
        telemetry = doc["telemetry"]
        doc["telemetry_fresh"] = bool(telemetry and 0 <= now_m-telemetry.get("record_monotonic",-1e30) < self.stale_s)
        doc["cameras"] = {name:{**meta,
            "age_s":now_m-refs[name].recv_monotonic,
            "fresh":0 <= now_m-refs[name].recv_monotonic < self.stale_s
                    and -.05 <= now_w-refs[name].source_unix < self.stale_s}
            for name,meta in doc["cameras"].items()}
        return doc, refs

    def sample_once(self) -> None:
        status = self.status_fn()
        packet = self.publication.latest()
        active = status.get("state") == "ARMED"
        control_sample = active and packet is not None and packet.get("epoch") == status.get("epoch")
        refs, error = {}, None
        telemetry = None
        if control_sample:
            telemetry = {k: v for k, v in packet.items() if k != "camera_refs"}
            refs = packet.get("camera_refs") or {}
        else:
            if self.cameras is not None:
                try:
                    refs = self.cameras.snapshot_refs(self.stale_s)
                except Exception as exc:
                    error = str(exc)
            if self.idle_feedback is not None:
                telemetry = self.idle_feedback()
        now_m, now_w = time.monotonic(), time.time()
        fresh = bool(telemetry is not None and 0 <= now_m - telemetry.get("record_monotonic", -1e30) < self.stale_s)
        stamps = [r.source_unix for r in refs.values()]
        cameras = {}
        for name, ref in refs.items():
            age = now_m - ref.recv_monotonic
            cameras[name] = dict(seq=ref.seq, source_unix=ref.source_unix, age_s=age,
                fresh=0 <= age < self.stale_s and -.05 <= now_w-ref.source_unix < self.stale_s,
                color_shape=list(ref.color.shape), depth_shape=list(ref.depth.shape) if ref.depth is not None else None)
        with self._lock:
            self._seq += 1
            seq = self._seq
            for name, meta in cameras.items():
                meta["color_url"] = f"/v1/cameras/{name}/color.jpg?sample={seq}"
                meta["depth_url"] = f"/v1/cameras/{name}/depth.npy?sample={seq}"
            doc = dict(schema_version=1, session_id=self.session_id, run_id=self.run_id,
                sample=seq, published_unix=now_w, state=status,
                kind="control_sample" if control_sample else "waiting_control_sample" if active else "idle_preview", telemetry=telemetry,
                telemetry_fresh=fresh, cameras=cameras, camera_metadata=self.camera_metadata,
                camera_pair_skew_s=max(stamps)-min(stamps) if stamps else None,
                camera_error=error, preview_skipped=self.publication.skipped,
                camera_mode="single" if len(self.camera_metadata or cameras) == 1 else
                            "dual" if len(self.camera_metadata or cameras) == 2 else
                            "none" if not (self.camera_metadata or cameras) else "multi",
                commands=list(self._results.values()))
            self._samples[seq] = (doc, refs)
            while len(self._samples) > 8:
                self._samples.popitem(last=False)

    def start(self) -> None:
        """Bind localhost only. Never starts cameras, ROS or a robot connection."""
        api = self

        class Server(ThreadingHTTPServer):
            daemon_threads = True
            request_queue_size = 16
            slots = threading.BoundedSemaphore(16)

            def process_request(self, request: Any, client_address: Any) -> None:
                if not self.slots.acquire(blocking=False):
                    self.shutdown_request(request)
                    return
                try:
                    super().process_request(request, client_address)
                except BaseException:
                    self.slots.release()
                    raise

            def process_request_thread(self, request: Any, client_address: Any) -> None:
                try:
                    request.settimeout(2.0)
                    super().process_request_thread(request, client_address)
                finally:
                    self.slots.release()

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args: Any) -> None:
                pass

            def reply(self, code: int, body: Any, content_type: str = "application/json") -> None:
                data = json.dumps(body, allow_nan=False).encode() if content_type == "application/json" else body
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                self.wfile.write(data)

            def authorized(self) -> bool:
                if not secrets.compare_digest(self.headers.get("Authorization", ""), "Bearer " + api.token):
                    self.reply(401, {"error": "Bearer token required (local token file)"})
                    return False
                return True

            def do_GET(self) -> None:
                if not self.authorized():
                    return
                parsed = urlsplit(self.path)
                try:
                    if parsed.path == "/v1/events":
                        self.send_response(200)
                        self.send_header("Content-Type", "text/event-stream")
                        self.send_header("Cache-Control", "no-store")
                        self.end_headers()
                        previous = -1
                        while not api._stop.is_set():
                            doc, _ = api.snapshot()
                            if doc["sample"] != previous:
                                previous = doc["sample"]
                                self.wfile.write(("event: snapshot\ndata: " + json.dumps(doc) + "\n\n").encode())
                                self.wfile.flush()
                            api._stop.wait(.1)
                        return
                    query = parse_qs(parsed.query)
                    sample = int(query["sample"][0]) if "sample" in query else None
                    doc, refs = api.snapshot(sample)
                    if parsed.path in ("/v1/status", "/v1/snapshot"):
                        self.reply(200, doc)
                        return
                    parts = parsed.path.strip("/").split("/")
                    if len(parts) == 4 and parts[:2] == ["v1", "cameras"]:
                        name, kind = parts[2:]
                        ref = refs.get(name)
                        if ref is None:
                            self.reply(404, {"error": "Camera frame unavailable"})
                        elif kind == "color.jpg":
                            from PIL import Image
                            stream = io.BytesIO()
                            Image.fromarray(ref.color[:, :, ::-1]).save(stream, format="JPEG", quality=80)
                            self.reply(200, stream.getvalue(), "image/jpeg")
                        elif kind == "depth.npy" and ref.depth is not None:
                            stream = io.BytesIO()
                            np.save(stream, ref.depth, allow_pickle=False)
                            self.reply(200, stream.getvalue(), "application/octet-stream")
                        else:
                            self.reply(404, {"error": "Unknown frame type"})
                        return
                    self.reply(404, {"error": "Unknown endpoint"})
                except LookupError as exc:
                    self.reply(410, {"error": str(exc)})
                except ValueError as exc:
                    self.reply(400, {"error": str(exc)})
                except (BrokenPipeError, ConnectionError, TimeoutError):
                    return

            def do_POST(self) -> None:
                if not self.authorized():
                    return
                if self.path != "/v1/commands":
                    self.reply(404, {"error": "Unknown endpoint"})
                    return
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if not 1 <= length <= 4096:
                        raise ValueError("JSON body must be 1..4096 bytes")
                    payload = json.loads(self.rfile.read(length))
                    if not isinstance(payload, dict):
                        raise ValueError("JSON object required")
                    self.reply(202, api.submit(payload))
                except (ValueError, TypeError) as exc:
                    self.reply(400, {"error": str(exc)})
                except queue.Full:
                    self.reply(429, {"error": "Command queue full; command not accepted"})

        self.token_file.parent.mkdir(parents=True, exist_ok=True)
        # Never overwrite a token from a different running process.
        fd = os.open(self.token_file, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        try:
            with os.fdopen(fd, "w") as stream:
                stream.write(self.token + "\n")
            self._http = Server(("127.0.0.1", self.port), Handler)
            self.port = self._http.server_port
            self.sample_once()
            self._threads = [threading.Thread(target=self._http.serve_forever, daemon=True, name="teleop_api_http"),
                             threading.Thread(target=self._sample_loop, daemon=True, name="teleop_api_samples")]
            for thread in self._threads:
                thread.start()
        except BaseException:
            if self._http is not None:
                self._http.server_close()
            self.token_file.unlink(missing_ok=True)
            raise

    def _sample_loop(self) -> None:
        while not self._stop.wait(.1):
            try:
                self.sample_once()
            except Exception:
                # Do not silently serve a previous healthy state after sampling fails.
                with self._lock:
                    self._samples.clear()

    def close(self) -> None:
        self._stop.set()
        if self._http is not None:
            self._http.shutdown()
            self._http.server_close()
        for thread in self._threads:
            thread.join(timeout=2.)
        self.token_file.unlink(missing_ok=True)
