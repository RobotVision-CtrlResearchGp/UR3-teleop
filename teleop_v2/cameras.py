"""Camera identity validation; never discovers or opens devices on import."""

from __future__ import annotations

from typing import Sequence


def validate_camera_specs(specs: Sequence[str], *, require_dual_realsense: bool = False,
                          mode: str = "auto") -> tuple[str, ...]:
    if mode not in ("auto", "single", "dual"):
        raise ValueError("Camera mode must be auto, single or dual")
    normalized = []
    for spec in specs:
        kind, sep, serial = spec.strip().partition(":")
        kind, serial = kind.strip().lower(), serial.strip()
        if not sep or kind not in ("realsense", "orbbec") or not serial or ":" in serial:
            raise ValueError(f"Camera must be realsense:SERIAL or orbbec:SERIAL, got {spec!r}")
        normalized.append(f"{kind}:{serial}")
    if len(set(normalized)) != len(normalized):
        raise ValueError("Duplicate camera identity: each stream needs a different physical device")
    if mode == "single" and len(normalized) != 1:
        raise ValueError("Single-camera mode requires exactly one camera")
    if (require_dual_realsense or mode == "dual") and (len(normalized) != 2 or any(
        not spec.startswith("realsense:") for spec in normalized
    )):
        raise ValueError("Dual RealSense profile requires exactly two distinct realsense:SERIAL entries")
    return tuple(normalized)
