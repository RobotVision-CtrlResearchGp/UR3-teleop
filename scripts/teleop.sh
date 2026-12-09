#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/scripts/activate.sh"
cd "$root"
exec python teleop_unified.py --save-path "${UR3_DATA_DIR:-$root/data}" "$@"
