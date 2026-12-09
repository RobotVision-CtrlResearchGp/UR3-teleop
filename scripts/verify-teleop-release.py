#!/usr/bin/env python3
"""Verify all files in an extracted release against RELEASE.json (no device access)."""
import argparse
import hashlib
import json
from pathlib import Path


def verify(root):
    root=Path(root).resolve()
    manifest=json.loads((root/"RELEASE.json").read_text())
    errors=[]
    for name,expected in manifest["sha256"].items():
        path=(root/name).resolve()
        if not path.is_relative_to(root) or not path.is_file():
            errors.append(name+": missing/unsafe")
        elif hashlib.sha256(path.read_bytes()).hexdigest()!=expected:
            errors.append(name+": checksum mismatch")
    return dict(version=manifest["version"],checked=len(manifest["sha256"]),errors=errors)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",nargs="?",type=Path,default=Path(__file__).resolve().parents[1])
    args=parser.parse_args()
    report=verify(args.root)
    print(json.dumps(report,indent=2))
    raise SystemExit(1 if report["errors"] else 0)
