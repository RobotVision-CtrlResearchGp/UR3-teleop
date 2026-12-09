#!/usr/bin/env bash
# No device is opened unless the operator explicitly selects hardware.
set -euo pipefail
release_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
release_mode="${1:-selftest}"
if [[ "$release_mode" == --help || "$release_mode" == -h ]]; then
    echo 'Usage: start-teleop-release.sh [selftest|hardware|check] [teleop_v2 options]'
    echo 'Set UR3_CAMERA_MODE=auto|single|dual. auto accepts one or two configured views.'
    echo 'Set UR3_VIEW=local for a native server window; api (default), both, or none are also supported.'
    echo 'Source ROS Jazzy and your local env file first. check only prints arguments.'
    exit 0
fi
if [[ $# -gt 0 ]]; then shift; fi
release_python="${UR3_RELEASE_PYTHON:-$release_root/.runtime/smooth-trial-venv/bin/python}"
if [[ ! -x "$release_python" ]]; then
    echo 'Set UR3_RELEASE_PYTHON to the prepared Python 3.12 environment.' >&2
    exit 2
fi
export PYTHONDONTWRITEBYTECODE=1
if [[ "$release_mode" == selftest ]]; then
    exec "$release_python" "$release_root/teleop_v2.py" --mode offline "$@"
fi
if [[ "$release_mode" != hardware && "$release_mode" != check ]]; then
    echo "Unknown mode: $release_mode" >&2; exit 2
fi
: "${UR3_CAMERA_0:?Set first realsense:SERIAL}"
release_camera_mode="${UR3_CAMERA_MODE:-auto}"
release_cameras=("$UR3_CAMERA_0")
if [[ "$release_camera_mode" != single && -n "${UR3_CAMERA_1:-}" ]]; then
    release_cameras+=("$UR3_CAMERA_1")
fi
"$release_python" - "$release_root" "$release_camera_mode" "${release_cameras[@]}" <<'PY'
import sys
sys.path.insert(0, sys.argv[1])
from teleop_v2.cameras import validate_camera_specs
validate_camera_specs(sys.argv[3:], mode=sys.argv[2])
PY
# Preserve the latest site profile explicitly; limits concern generated targets.
release_defaults_text="$("$release_python" "$release_root/scripts/teleop-launch-defaults.py")"
mapfile -t release_defaults <<< "$release_defaults_text"
release_args=("$release_root/teleop_v2.py" --mode hardware --target-mode pose_6d
    --calibration "${UR3_CALIBRATION:-$release_root/config/teleop_v2_calibration.json}"
    --host "${UR3_ROBOT_IP:-192.168.1.120}"
    --ballistic "${release_defaults[@]}"
    --camera-mode "$release_camera_mode")
case "${UR3_VIEW:-api}" in
    local) release_args+=(--local-preview) ;;
    api) release_args+=(--api-port "${UR3_API_PORT:-8765}") ;;
    both) release_args+=(--local-preview --api-port "${UR3_API_PORT:-8765}") ;;
    none) ;;
    *) echo 'UR3_VIEW must be local, api, both or none' >&2; exit 2 ;;
esac
for release_camera in "${release_cameras[@]}"; do release_args+=(--camera "$release_camera"); done
if [[ -n "${UR3_GRIPPER_SERIAL_PORT:-}" ]]; then
    release_args+=(--gripper-port "$UR3_GRIPPER_SERIAL_PORT")
fi
if [[ "$release_mode" == check ]]; then
    printf '%q ' "$release_python" "${release_args[@]}" "$@"
    printf '\n'
    exit 0
fi
echo 'Starting PAUSED. Local terminal r starts motion; g yes moves to ready. No automatic arming.'
exec "$release_python" "${release_args[@]}" "$@"
