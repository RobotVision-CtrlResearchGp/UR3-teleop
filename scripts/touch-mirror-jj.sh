#!/usr/bin/env bash
# Physical Touch -> UR3 test. Isaac separately mirrors measured UR3 joints.
# Startup stays paused; the operator arms with r. No camera recording.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/scripts/activate-jj.sh"
cd "$root"
exec python teleop_unified.py \
    --guarded-teach --control-mode servoj --control-rate 10 \
    --servoj-lookahead .2 --servoj-gain 150 \
    --no-gripper \
    --cameras 0 --no-recording --touch-scale "$UR3_TOUCH_SCALE" \
    --teach-joint-range-deg "$UR3_TOUCH_JOINT_RANGE_DEG" \
    --touch-input-limit clamp --save-commands \
    --save-path "$UR3_DATA_DIR" "$@"
