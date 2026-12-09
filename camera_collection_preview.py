"""Read-only native preview of collector-owned frames; never opens a camera."""
from __future__ import annotations

import multiprocessing
import os
import queue
import threading
import time


def _window(samples, stopped, ready, errors, camera_info, fps):
    try:
        import tkinter as tk
        from PIL import Image, ImageTk

        root = tk.Tk()
        root.title("UR3 Camera Preview")
        names = tuple(name for name, _profile in camera_info)
        root.geometry(f"{680 * len(names)}x580")
        root.configure(bg="#111827")
        header = tk.Label(root, text="Waiting for camera frames", font=("DejaVu Sans", 16, "bold"),
                          bg="#111827", fg="white")
        header.pack(pady=(12, 6))
        tk.Label(root, text=f"Preview target: {fps:g} fps | r / s / q: operator terminal",
                 bg="#111827", fg="#cbd5e1").pack()
        tk.Label(root, text="Close / Esc closes preview only. Motion stop: terminal s + Enter.",
                 bg="#111827", fg="#fbbf24").pack(pady=(4, 8))
        panels = tk.Frame(root, bg="#111827")
        panels.pack(fill="both", expand=True, padx=12, pady=8)
        labels, photos = {}, {}
        for idx, (name, profile) in enumerate(camera_info):
            panel = tk.Frame(panels, bg="#111827")
            panel.grid(row=0, column=idx, sticky="nsew", padx=4)
            tk.Label(panel, text=f"{name} | {profile}", bg="#111827", fg="white").pack(pady=(0, 6))
            label = tk.Label(panel, text=name + ": waiting", bg="#0b1220", fg="white")
            label.pack(fill="both", expand=True)
            panels.columnconfigure(idx, weight=1)
            labels[name] = label
        panels.rowconfigure(0, weight=1)
        latest = None

        def close():
            stopped.set()
            root.destroy()

        def update():
            nonlocal latest
            tick = time.monotonic()
            if stopped.is_set():
                root.destroy()
                return
            try:
                while True:
                    latest = samples.get_nowait()
            except queue.Empty:
                pass
            fresh_count = 0
            for name, label in labels.items():
                frame = latest.get(name) if latest else None
                if frame is None or not 0 <= time.monotonic() - frame[0] < .30:
                    label.configure(image="", text=name + ": no fresh frame")
                    photos.pop(name, None)
                    continue
                image = Image.fromarray(frame[2][:, :, ::-1])
                image.thumbnail((max(200, label.winfo_width()), max(150, label.winfo_height())))
                photos[name] = ImageTk.PhotoImage(image)
                label.configure(image=photos[name], text="")
                fresh_count += 1
            header.configure(text=f"LIVE | {fresh_count}/{len(names)} camera(s) | RGB"
                             if fresh_count else "STALE | Waiting for fresh camera frames")
            if fresh_count == len(names) and not ready.is_set():
                # Report ready only after an image has actually been passed to Tk.
                root.update_idletasks()
                ready.set()
            delay_ms = max(1, round(1000 * (1.0 / fps - (time.monotonic() - tick))))
            root.after(delay_ms, update)

        root.protocol("WM_DELETE_WINDOW", close)
        root.bind("<Escape>", lambda _event: close())
        root.after(0, update)
        root.mainloop()
    except BaseException as exc:
        errors.put(f"{type(exc).__name__}: {exc}")
    finally:
        stopped.set()


class CameraCollectionPreview:
    """Bounded background sampling and isolated GUI, independent of recording cadence."""

    def __init__(self, streams, fps=30.0):
        if not 0 < fps <= 60:
            raise ValueError("preview fps must be in (0, 60]")
        self.streams = streams
        self.fps = float(fps)
        context = multiprocessing.get_context("spawn")
        self.samples = context.Queue(maxsize=1)
        self.errors = context.Queue(maxsize=1)
        self.stopped, self.ready = context.Event(), context.Event()
        self.process = context.Process(target=_window, args=(self.samples, self.stopped, self.ready,
                                       self.errors, tuple((s.name, f"{s.spec.width} x {s.spec.height} @ {s.spec.fps} fps")
                                                          for s in streams), self.fps), daemon=True)
        self.thread = None

    def start(self):
        if not os.environ.get("DISPLAY"):
            raise RuntimeError("Local preview requires a desktop DISPLAY; use the desktop button or omit --local-preview")
        self.process.start()
        self.thread = threading.Thread(target=self._sample, name="collector-preview-sampler", daemon=True)
        self.thread.start()
        deadline = time.monotonic() + 8
        while not self.ready.wait(.05):
            if self.stopped.is_set() or not self.process.is_alive() or time.monotonic() >= deadline:
                try:
                    detail = self.errors.get(timeout=.2)
                except queue.Empty:
                    detail = "preview closed or did not display fresh frames within 8 seconds"
                raise RuntimeError(f"Camera preview startup failed: {detail}")
        print(f"[collect_camera_data] Preview ready | target={self.fps:g} fps | live camera window opened", flush=True)

    def _sample(self):
        while not self.stopped.is_set():
            sample = {}
            for stream in self.streams:
                packet = stream.latest()
                if packet is not None:
                    sample[stream.name] = (packet.recv_monotonic, packet.seq, packet.color)
            try:
                self.samples.put_nowait(sample)
            except queue.Full:
                pass
            self.stopped.wait(1.0 / self.fps)

    def close(self):
        self.stopped.set()
        if self.thread is not None:
            self.thread.join(timeout=1)
        if self.process.pid is not None:
            self.process.join(timeout=2)
            if self.process.is_alive():
                self.process.terminate()  # Only the display process, with no device/control ownership.
                self.process.join(timeout=1)
        for channel in (self.samples, self.errors):
            channel.cancel_join_thread()
            channel.close()
