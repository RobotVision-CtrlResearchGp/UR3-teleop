"""Validate and export a closed episode as a local, checksummed data bundle."""

from __future__ import annotations

import hashlib
import io
import json
from pathlib import Path
import tarfile
from typing import Any

import numpy as np


def export_episode(episode_dir: Path, destination: Path, *, require_dual: bool = False) -> dict[str, Any]:
    """No network and no device access. Refuses live sessions, missing pairs and unsafe paths."""
    episode_dir, destination = Path(episode_dir).resolve(), Path(destination)
    summary_path = episode_dir.parent / "summary.json"
    if not summary_path.is_file():
        raise ValueError("Session must be closed (parent summary.json required) before export")
    metadata_path, telemetry_path = episode_dir/"episode_meta.json", episode_dir/"telemetry.jsonl"
    metadata = json.loads(metadata_path.read_text())
    rows = [json.loads(line) for line in telemetry_path.read_text().splitlines()]
    if not rows:
        raise ValueError("Episode contains no telemetry records")
    expected = set(rows[0].get("cameras", {}))
    if require_dual and len(expected) != 2:
        raise ValueError("Dual-camera export requires two cameras on every record")
    files = {metadata_path, telemetry_path}
    previous_frame, previous_time = -1, float("-inf")
    max_skew = 0.
    for row in rows:
        if row["frame"] <= previous_frame or row["record_unix"] <= previous_time:
            raise ValueError("Frames and timestamps must strictly advance")
        previous_frame, previous_time = row["frame"], row["record_unix"]
        if set(row.get("cameras", {})) != expected:
            raise ValueError("Camera set changed or a frame pair is missing")
        for key in ("actual_q", "actual_qd", "committed_q"):
            values = np.asarray(row[key], dtype=float)
            if values.shape != (6,) or not np.isfinite(values).all():
                raise ValueError(f"Invalid six-joint data: {key}")
        stamps = []
        for name, camera in row["cameras"].items():
            stamps.append(float(camera["source_unix"]))
            for kind in ("color", "depth"):
                relative = camera.get(kind + "_file")
                if not isinstance(relative, str):
                    raise ValueError(f"Missing {name} {kind} file reference")
                path = (episode_dir/relative).resolve()
                if not path.is_relative_to(episode_dir) or path.suffix != ".npy":
                    raise ValueError("Camera reference escapes episode directory or is not an NPY file")
                if path in files:
                    raise ValueError("A camera file is referenced more than once")
                image = np.load(path, mmap_mode="r", allow_pickle=False)
                if kind == "color" and (image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8):
                    raise ValueError("Color must be HxWx3 uint8 BGR")
                if kind == "depth" and (image.ndim != 2 or image.dtype != np.uint16):
                    raise ValueError("Depth must be HxW uint16 millimetres")
                files.add(path)
        if stamps:
            if not np.isfinite(stamps).all():
                raise ValueError("Invalid camera timestamp")
            max_skew = max(max_skew, max(stamps)-min(stamps))
    source_files = {str(p.relative_to(episode_dir)): p for p in files}
    source_files["session_summary.json"] = summary_path
    hashes = {name: hashlib.sha256(path.read_bytes()).hexdigest() for name,path in source_files.items()}
    manifest = dict(schema_version=1, episode=metadata.get("episode"), records=len(rows),
        camera_names=sorted(expected), max_camera_pair_skew_s=max_skew,
        synchronization="latest fresh per-camera frames; no hardware exposure-sync guarantee",
        session_summary=json.loads(summary_path.read_text()), sha256=hashes)
    destination.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive creation: no existing export is ever overwritten.
    with destination.open("xb") as output:
        try:
            with tarfile.open(fileobj=output, mode="w:gz") as archive:
                for name,path in sorted(source_files.items()):
                    archive.add(path, arcname=name, recursive=False)
                payload = json.dumps(manifest, indent=2).encode()
                info = tarfile.TarInfo("dataset-manifest.json")
                info.size = len(payload)
                archive.addfile(info, io.BytesIO(payload))
        except BaseException:
            destination.unlink(missing_ok=True)
            raise
    return dict(output=str(destination), records=len(rows), cameras=sorted(expected),
                archive_sha256=hashlib.sha256(destination.read_bytes()).hexdigest())
