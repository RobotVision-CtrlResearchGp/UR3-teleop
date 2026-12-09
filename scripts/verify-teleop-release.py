#!/usr/bin/env python3
"""Strictly verify a pristine extracted release against RELEASE.json (no device access)."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate manifest key: {key}")
        result[key] = value
    return result


def verify(root):
    root = Path(root).resolve()
    errors = []
    report = dict(version=None, checked=0, errors=errors)
    manifest_path = root / "RELEASE.json"
    try:
        if manifest_path.is_symlink() or not manifest_path.is_file():
            raise ValueError("RELEASE.json must be a regular file, not a symbolic link")
        manifest = json.loads(manifest_path.read_text(), object_pairs_hook=_unique_object)
        if not isinstance(manifest, dict):
            raise ValueError("Manifest must be a JSON object")
        version = manifest.get("version")
        if not isinstance(version, str) or not version.strip():
            raise ValueError("Manifest version must be a non-empty string")
        report["version"] = version
        hashes = manifest.get("sha256")
        if not isinstance(hashes, dict) or not hashes:
            raise ValueError("Manifest sha256 must be a non-empty object")
        for name, digest in hashes.items():
            path = Path(name)
            if (not name or path.is_absolute() or ".." in path.parts or "\\" in name
                    or path.as_posix() != name or name == "RELEASE.json"):
                raise ValueError(f"Invalid manifest file path: {name!r}")
            if not isinstance(digest, str) or re.fullmatch(r"[0-9a-f]{64}", digest) is None:
                raise ValueError(f"Invalid SHA-256 for {name}")
    except (OSError, UnicodeError, ValueError) as exc:
        errors.append(f"Invalid manifest: {exc}")
        return report

    actual = set()

    def walk_error(exc):
        raise exc

    try:
        for directory, dirs, files in os.walk(root, followlinks=False, onerror=walk_error):
            for name in dirs[:]:
                path = Path(directory) / name
                if path.is_symlink():
                    errors.append(f"{path.relative_to(root)}: symbolic link not allowed")
                    dirs.remove(name)
            for name in files:
                path = Path(directory) / name
                relative = path.relative_to(root).as_posix()
                if path.is_symlink() or not path.is_file():
                    errors.append(f"{relative}: not a regular file / symbolic link not allowed")
                else:
                    actual.add(relative)
    except OSError as exc:
        errors.append(f"Cannot enumerate release: {exc}")
        return report

    expected = set(hashes)
    for name in sorted(actual - expected - {"RELEASE.json"}):
        errors.append(f"{name}: unexpected file")
    for name in sorted(expected - actual):
        errors.append(f"{name}: missing/unsafe")
    for name in sorted(expected & actual):
        try:
            digest = hashlib.sha256((root / name).read_bytes()).hexdigest()
            report["checked"] += 1
            if digest != hashes[name]:
                errors.append(f"{name}: checksum mismatch")
        except OSError as exc:
            errors.append(f"{name}: unreadable: {exc}")
    return report


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",nargs="?",type=Path,default=Path(__file__).resolve().parents[1])
    args=parser.parse_args()
    report=verify(args.root)
    print(json.dumps(report,indent=2))
    raise SystemExit(1 if report["errors"] else 0)
