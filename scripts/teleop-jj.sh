#!/usr/bin/env bash
# Physical teleoperation; teach-jj.sh adds paused startup. See JJ_UR3_SETUP.md.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/scripts/activate-jj.sh"
cd "$root"
python scripts/check-jj-cameras.py
camera_args=()
for camera_spec in "$UR3_CAMERA_0" "$UR3_CAMERA_1"; do
    if [[ -n "$camera_spec" ]]; then
        camera_args+=(--camera "$camera_spec")
    fi
done
exec python teleop_unified.py --save-path "$UR3_DATA_DIR" \
    "${camera_args[@]}" "$@"
