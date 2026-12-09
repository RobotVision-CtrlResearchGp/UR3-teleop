"""Review completed camera episodes without camera or robot ownership."""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from datetime import datetime
import fcntl
import errno
import json
from pathlib import Path
import queue
import shutil
import tempfile
import threading
import time
import uuid


def atomic_json(target: Path, value: dict) -> None:
    temporary = target.parent / f".json-{uuid.uuid4().hex}.tmp"
    try:
        temporary.write_text(json.dumps(value, indent=2), encoding="utf-8")
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)


def write_status(directory: Path, value: dict) -> None:
    """Publish a complete state after all episode data has finished writing."""
    atomic_json(directory / "episode_status.json", value)


class EpisodeReviewStore:
    def __init__(self, run_dir: Path):
        self.root = Path(run_dir).resolve(strict=True)

    @property
    def save_directory(self) -> Path:
        settings = self.root / "review_settings.json"
        if not settings.exists():
            return self.root
        return Path(json.loads(settings.read_text(encoding="utf-8"))["save_directory"])

    def keep_parent(self) -> Path:
        selected = self.save_directory
        return self.root if selected == self.root else selected / self.root.name

    def set_save_directory(self, directory: Path, output_config: Path | None = None) -> None:
        directory = Path(directory).expanduser().resolve()
        if any(directory.is_relative_to(self.root / name) for name in ("pending", "discarded")):
            raise ValueError("请选择待审核/回收目录以外的保存位置")
        directory.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryFile(dir=directory):
            pass  # Verify write permission before changing any setting.
        with self._lock():
            settings = self.root / "review_settings.json"
            previous = json.loads(settings.read_text()) if settings.exists() else None
            atomic_json(settings, {"save_directory": str(directory)})
            try:
                if output_config is not None:
                    # Several review windows may update the shared next-session preference.
                    with output_config.with_suffix(".lock").open("a") as config_lock:
                        fcntl.flock(config_lock, fcntl.LOCK_EX)
                        config = json.loads(output_config.read_text(encoding="utf-8"))
                        config["output_root"] = str(directory)
                        atomic_json(output_config, config)
            except BaseException:
                atomic_json(settings, previous) if previous is not None else settings.unlink(missing_ok=True)
                raise

    def pending(self) -> list[dict]:
        result = []
        for path in (self.root / "pending").glob("episode_*/episode_status.json"):
            try:
                state = json.loads(path.read_text(encoding="utf-8"))
                if state.get("state") == "pending":
                    result.append(state)
            except (OSError, ValueError):
                continue
        return sorted(result, key=lambda row: int(row["episode"]))

    @contextmanager
    def _lock(self):
        with (self.root / ".review.lock").open("a") as handle:
            fcntl.flock(handle, fcntl.LOCK_EX)
            yield

    def decide(self, episode: int, decision: str) -> Path:
        if type(episode) is not int or episode < 0 or decision not in ("keep", "discard"):
            raise ValueError("Expected a nonnegative episode number and keep/discard")
        with self._lock():
            pending_root = self.root / "pending"
            source = pending_root / f"episode_{episode}"
            if pending_root.is_symlink() or source.is_symlink() or source.resolve().parent != pending_root:
                raise ValueError("Review source must be an episode inside this run's pending directory")
            state = json.loads((source / "episode_status.json").read_text(encoding="utf-8"))
            if state.get("state") != "pending" or state.get("episode") != episode:
                raise ValueError("Episode is still recording or has already been reviewed")
            parent = self.keep_parent() if decision == "keep" else self.root / "discarded"
            if parent.is_symlink():
                raise ValueError("Review destination cannot be a symbolic link")
            parent.mkdir(parents=True, exist_ok=True)
            destination = parent / source.name
            if destination.exists() or destination.is_symlink():
                raise FileExistsError(f"Refusing to overwrite {destination}")
            # Moving is atomic on the same filesystem. No writer accesses this episode after pending.
            state.update(state="kept" if decision == "keep" else "discarded",
                         reviewed_unix=time.time(), saved_path=str(destination))
            try:
                source.rename(destination)
            except OSError as exc:
                if exc.errno != errno.EXDEV:
                    raise
                # A selected disk may be on another filesystem. Publish only a fully copied episode.
                staging = parent / f".copy-{uuid.uuid4().hex}"
                try:
                    shutil.copytree(source, staging)
                    for item in source.rglob("*"):
                        if item.is_file() and item.stat().st_size != (staging / item.relative_to(source)).stat().st_size:
                            raise OSError("跨磁盘复制校验失败，待审核数据已保留")
                    write_status(staging, state)
                    staging.rename(destination)
                except BaseException:
                    shutil.rmtree(staging, ignore_errors=True)
                    raise
                # Preserve a recovery copy if removing the old copy is interrupted or denied.
                write_status(source, state)
                shutil.rmtree(source, ignore_errors=True)
                return destination
            try:
                write_status(destination, state)
            except BaseException:
                destination.rename(source)
                raise
            return destination


def run_window(run_dir: Path, ready_file: Path | None = None, output_config: Path | None = None) -> None:
    import tkinter as tk
    from tkinter import filedialog, messagebox

    store = EpisodeReviewStore(run_dir)
    if output_config is not None and not (store.root / "review_settings.json").exists():
        selected = Path(json.loads(output_config.read_text(encoding="utf-8"))["output_root"]).expanduser()
        if not selected.is_absolute():
            selected = Path(__file__).resolve().parent / selected
        store.set_save_directory(selected)
    root = tk.Tk()
    root.title("UR3 回合审核 — 保留 / 丢弃")
    root.geometry("900x600")
    root.configure(bg="#111827")
    tk.Label(root, text="回合审核", font=("Sans", 18, "bold"), bg="#111827", fg="white").pack(pady=(12, 5))
    tk.Label(root, text="每轮写盘完成后在此确认；审核不影响遥操作或下一轮采集。",
             bg="#111827", fg="#cbd5e1").pack()
    tk.Label(root, text="保留：加入有效数据  |  丢弃：移入 discarded 回收目录  |  未确认：留在 pending",
             bg="#111827", fg="#fbbf24").pack(pady=5)
    save_path = tk.StringVar(value=str(store.save_directory))
    save_detail = tk.StringVar(value=f"回合保留位置：{store.keep_parent()}/episode_编号")
    path_row = tk.Frame(root, bg="#111827")
    path_row.pack(fill="x", padx=16, pady=(6, 2))
    tk.Label(path_row, text="保存目录：", bg="#111827", fg="white").pack(side="left")
    tk.Entry(path_row, textvariable=save_path, state="readonly").pack(side="left", fill="x", expand=True, padx=6)
    completed = queue.Queue()
    busy = False

    def change_directory():
        if busy:
            message.set("正在保留回合，请稍候再修改目录。")
            return
        selected = filedialog.askdirectory(parent=root, title="选择采集数据保存目录", initialdir=store.save_directory)
        if selected:
            try:
                store.set_save_directory(Path(selected), output_config)
                save_path.set(str(store.save_directory))
                save_detail.set(f"回合保留位置：{store.keep_parent()}/episode_编号")
                message.set("保存目录已更新；之后保留的回合使用新目录，下次启动也使用该目录。"
                            if output_config is not None else "之后保留的回合使用新目录。")
            except (OSError, ValueError) as exc:
                messagebox.showerror("目录修改失败", str(exc), parent=root)

    tk.Button(path_row, text="更改目录…", command=change_directory).pack(side="right")
    tk.Label(root, textvariable=save_detail, bg="#111827", fg="#cbd5e1", wraplength=860).pack(padx=16, pady=2)
    tk.Label(root, text="更改目录用于待审核回合的保留位置；已保留的数据不自动搬动。",
             bg="#111827", fg="#9ca3af").pack()
    listing = tk.Listbox(root, font=("Sans", 12), height=6, selectmode="single", exportselection=False)
    listing.pack(fill="both", expand=True, padx=16, pady=8)
    message = tk.StringVar(value="等待回合结束并完成写盘…")
    tk.Label(root, textvariable=message, bg="#111827", fg="#e5e7eb", wraplength=720).pack(padx=16, pady=4)
    rows = []
    signature = None

    def refresh():
        nonlocal rows, signature, busy
        try:
            while True:
                decision, destination, error = completed.get_nowait()
                busy = False
                if error is not None:
                    messagebox.showerror("审核未完成", str(error), parent=root)
                else:
                    message.set(f"{'已保留' if decision == 'keep' else '已丢弃（可恢复）'}：{destination}")
        except queue.Empty:
            pass
        fresh = store.pending()
        stamp = [(row["episode"], row.get("frames", 0)) for row in fresh]
        if stamp != signature:
            selected = listing.curselection()
            selected_ep = rows[selected[0]]["episode"] if selected and rows else None
            rows, signature = fresh, stamp
            listing.delete(0, tk.END)
            for row in rows:
                ended = datetime.fromtimestamp(row["finished_unix"]).strftime("%H:%M:%S")
                listing.insert(tk.END, f"episode_{row['episode']}  |  {row.get('frames', 0)} 组  |  结束 {ended}")
            if rows:
                idx = next((i for i, row in enumerate(rows) if row["episode"] == selected_ep), 0)
                listing.selection_set(idx)
                listing.activate(idx)
                message.set(f"有 {len(rows)} 个待审核回合。请选择后保留或丢弃。")
        root.after(300, refresh)

    def decide(decision):
        nonlocal busy
        if busy:
            return
        selected = listing.curselection()
        if not selected or not rows:
            message.set("请先选择一个已完成的回合。")
            return
        ep = rows[selected[0]]["episode"]
        if decision == "discard" and not messagebox.askyesno(
                "确认丢弃", f"将 episode_{ep} 移入 discarded 回收目录？\n该回合不会列入有效数据。",
                parent=root, default="no"):
            return
        busy = True
        message.set("正在保存回合，请稍候…" if decision == "keep" else "正在移入回收目录…")

        def work():
            try:
                completed.put((decision, store.decide(ep, decision), None))
            except (OSError, ValueError) as exc:
                completed.put((decision, None, exc))
        threading.Thread(target=work, name="episode-review-save").start()

    actions = tk.Frame(root, bg="#111827")
    actions.pack(pady=(4, 10))
    tk.Button(actions, text="保留本回合", width=18, command=lambda: decide("keep")).pack(side="left", padx=10)
    tk.Button(actions, text="丢弃本回合", width=18, command=lambda: decide("discard")).pack(side="left", padx=10)
    tk.Label(root, text=f"待审核数据：{store.root}\n关闭此窗口后，未确认数据继续保留。", bg="#111827", fg="#9ca3af",
             wraplength=860).pack(padx=12, pady=(0, 10))
    root.after(0, refresh)
    root.update_idletasks()
    if ready_file is not None:
        ready_file.write_text("ready\n", encoding="utf-8")
    root.mainloop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--ready-file", type=Path)
    parser.add_argument("--output-config", type=Path, default=Path(__file__).resolve().parent / "config/camera_collection.json")
    args = parser.parse_args()
    run_window(args.run_dir, args.ready_file, args.output_config)
