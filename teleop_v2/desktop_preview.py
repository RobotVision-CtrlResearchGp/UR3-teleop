"""Read-only native camera monitor. Local process IPC; no browser, HTTP or device owner.

Tk runs in a separate spawned process. Sampling, resizing and rendering never run
in the servo thread. Closing this monitor has no motion-control side effects.
"""

from __future__ import annotations

import importlib.util
import math
import multiprocessing
import os
import queue
import threading
import time
from typing import Any, Callable


def check_desktop_environment() -> None:
    if not os.environ.get("DISPLAY"):
        raise RuntimeError("Local preview needs DISPLAY. Start from a terminal on the server desktop, not a plain SSH terminal.")
    if importlib.util.find_spec("tkinter") is None or importlib.util.find_spec("PIL.ImageTk") is None:
        raise RuntimeError("Local preview requires python3-tk and Pillow ImageTk")


def sample_monitor(cameras: Any, status: Callable[[], dict[str, Any]],
                   feedback: Callable[[], dict[str, Any]], publication: Any,
                   stale_s: float = .30) -> dict[str, Any]:
    """Background-only snapshot, borrowing immutable CameraHub arrays without opening a device."""
    state = status()
    sample = dict(state=state, feedback=feedback(), cameras={}, camera_error=None,
                  sampled_monotonic=time.monotonic())
    packet = publication.latest() if publication is not None else None
    if (packet is not None and packet.get("epoch") == state.get("epoch")
            and 0 <= time.monotonic()-packet["record_monotonic"] < stale_s):
        sample["target_q"] = packet.get("committed_q")
    try:
        for name,ref in cameras.snapshot_refs(stale_s).items():
            sample["cameras"][name] = dict(color=ref.color, seq=ref.seq,
                source_unix=ref.source_unix, age_s=time.monotonic()-ref.recv_monotonic)
    except Exception as exc:
        sample["camera_error"] = str(exc)
    return sample


def format_joints(values: Any) -> str:
    if values is None or len(values) != 6:
        return "waiting for feedback"
    return "  ".join(f"J{i+1}={float(v):+.3f}" for i,v in enumerate(values))


def run_window(samples: Any, stopped: Any, ready: Any, startup_errors: Any,
               camera_names: tuple[str, ...]) -> None:
    """Child process entry point. Inputs are local samples only; no command channel exists."""
    root = None
    try:
        import tkinter as tk
        from PIL import Image, ImageTk

        root = tk.Tk()
        root.title("UR3 local camera preview — read only")
        root.configure(bg="#111827")
        root.geometry(f"{680 if len(camera_names) == 1 else 1260}x650")
        header = tk.Label(root, text="Waiting for camera samples", font=("DejaVu Sans",16,"bold"),
                          bg="#111827", fg="#e5e7eb", anchor="w")
        header.pack(fill="x", padx=16, pady=(12,4))
        note = tk.Label(root, text="READ ONLY  |  Close / Esc: preview only  |  Stop motion: terminal s + Enter or physical stop",
                        bg="#111827", fg="#fbbf24", anchor="w", wraplength=1200)
        note.pack(fill="x",padx=16,pady=(0,8))
        frame = tk.Frame(root,bg="#111827")
        frame.pack(fill="both",expand=True,padx=12)
        labels = {}
        for i,name in enumerate(camera_names):
            panel = tk.Frame(frame,bg="#1f2937")
            panel.grid(row=0,column=i,sticky="nsew",padx=4)
            frame.columnconfigure(i,weight=1)
            tk.Label(panel,text=name,font=("DejaVu Sans",12,"bold"),bg="#1f2937",fg="white").pack(pady=6)
            label = tk.Label(panel,text="Waiting for frames",bg="#0b1220",fg="#cbd5e1")
            label.pack(fill="both",expand=True)
            labels[name] = label
        frame.rowconfigure(0,weight=1)
        actual = tk.Label(root,text="Actual joints (rad): waiting for feedback",bg="#111827",fg="#e5e7eb",anchor="w")
        actual.pack(fill="x",padx=16,pady=(10,2))
        target = tk.Label(root,text="Submitted joints (rad): none",bg="#111827",fg="#cbd5e1",anchor="w")
        target.pack(fill="x",padx=16,pady=2)
        detail = tk.Label(root,text="",bg="#111827",fg="#9ca3af",anchor="w",wraplength=1200)
        detail.pack(fill="x",padx=16,pady=(2,12))
        latest = None
        photos = {}

        def close() -> None:
            stopped.set()
            root.destroy()

        def update() -> None:
            nonlocal latest
            if stopped.is_set():
                root.destroy()
                return
            try:
                while True:
                    latest = samples.get_nowait()
            except queue.Empty:
                pass
            fresh = latest is not None and 0 <= time.monotonic()-latest["sampled_monotonic"] < .5
            if not fresh:
                header.configure(text="PREVIEW STALE — waiting for fresh samples",fg="#fbbf24")
                for label in labels.values():
                    label.configure(image="",text="No fresh frame")
                photos.clear()
                actual.configure(text="Actual joints (rad): stale / unavailable")
                target.configure(text="Submitted joints (rad): stale / unavailable")
            else:
                state = latest["state"]
                capturing = "RECORDING" if state.get("capturing") else "NOT RECORDING"
                header.configure(text=f"{state.get('state','UNKNOWN')}  |  {capturing}  |  {len(camera_names)} camera(s)",
                                 fg="#fca5a5" if state.get("fault_reason") else "#e5e7eb")
                fb = latest["feedback"]
                fb_fresh = 0 <= time.monotonic()-fb.get("record_monotonic",-math.inf) < .3
                actual.configure(text="Actual joints (rad): " + format_joints(fb.get("actual_q") if fb_fresh else None))
                target.configure(text="Submitted joints (rad): " + format_joints(latest.get("target_q")))
                times = []
                for name,label in labels.items():
                    data = latest["cameras"].get(name)
                    if data is None or not -.05 <= time.time()-data["source_unix"] < .30:
                        label.configure(image="",text="No fresh frame")
                        photos.pop(name,None)
                        continue
                    # Source is BGR; use RGB only in this display process.
                    image = Image.fromarray(data["color"][:,:,::-1])
                    image.thumbnail((max(200,label.winfo_width()),max(150,label.winfo_height())))
                    photos[name] = ImageTk.PhotoImage(image)
                    label.configure(image=photos[name],text="")
                    times.append(data["source_unix"])
                skew = f"  pair skew={(max(times)-min(times))*1000:.1f} ms" if len(times)>1 else ""
                detail.configure(text=(state.get("fault_reason") or latest.get("camera_error") or
                    f"saved/enqueued={state.get('enqueued_frames',0)}  episode={state.get('episode',-1)}{skew}"))
            root.after(100,update)

        root.protocol("WM_DELETE_WINDOW",close)
        root.bind("<Escape>",lambda event:close())
        root.after(0,update)
        ready.set()
        root.mainloop()
    except BaseException as exc:
        try: startup_errors.put_nowait(f"{type(exc).__name__}: {exc}")
        except queue.Full: pass
        # Publish failure before waking the parent's startup wait.
        stopped.set()
        ready.set()
    finally:
        stopped.set()


class DesktopPreview:
    """Background sampler + bounded IPC + isolated native display process."""

    def __init__(self, *, cameras: Any, status: Callable[[], dict[str, Any]],
                 feedback: Callable[[], dict[str, Any]], publication: Any = None) -> None:
        self.cameras,self.status,self.feedback,self.publication = cameras,status,feedback,publication
        context = multiprocessing.get_context("spawn")
        self.samples = context.Queue(maxsize=1)
        self.errors = context.Queue(maxsize=1)
        self.stopped,self.ready = context.Event(),context.Event()
        self.process = context.Process(target=run_window,args=(self.samples,self.stopped,self.ready,self.errors,
            tuple(m["name"] for m in cameras.metadata())),name="ur3-local-preview",daemon=True)
        self.thread: threading.Thread | None = None
        self.skipped = 0

    def start(self) -> None:
        check_desktop_environment()
        self.process.start()
        if not self.ready.wait(5.):
            self.close()
            raise RuntimeError("Local preview window did not initialize within 5s")
        if self.stopped.is_set():
            error = "Window closed during startup"
            try: error = self.errors.get(timeout=.2)
            except queue.Empty: pass
            self.close()
            raise RuntimeError(f"Local preview startup failed: {error}")
        self.thread = threading.Thread(target=self._sample_loop,name="ur3-preview-sampler",daemon=True)
        self.thread.start()

    def _sample_loop(self) -> None:
        while not self.stopped.is_set() and self.process.is_alive():
            try:
                sample = sample_monitor(self.cameras,self.status,self.feedback,self.publication)
                self.samples.put_nowait(sample)
            except queue.Full:
                self.skipped += 1
            except Exception:
                # GUI expires old samples instead of keeping a previous healthy state visible.
                pass
            self.stopped.wait(.1)

    def close(self) -> None:
        self.stopped.set()
        if self.thread is not None:
            self.thread.join(timeout=1.)
        if self.process.pid is not None:
            self.process.join(timeout=1.)
            if self.process.is_alive():
                # Only the display process, which owns no camera/control resources.
                self.process.terminate()
                self.process.join(timeout=1.)
        for channel in (self.samples,self.errors):
            channel.cancel_join_thread()
            channel.close()
