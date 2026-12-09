#!/usr/bin/env python3
"""Export an already closed episode locally; never sends data or connects devices."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from teleop_v2.dataset import export_episode

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    parser.add_argument("output", type=Path, help="New .tar.gz path (never overwrites)")
    parser.add_argument("--require-dual", action="store_true", help="Optionally require two cameras; default accepts single or dual")
    args = parser.parse_args()
    try:
        report = export_episode(args.episode, args.output, require_dual=args.require_dual)
    except (ValueError, OSError, KeyError) as exc:
        parser.exit(1, f"Export failed: {exc}\n")
    print(json.dumps(report, indent=2))
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
