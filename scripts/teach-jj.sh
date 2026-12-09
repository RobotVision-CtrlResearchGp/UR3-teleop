#!/usr/bin/env bash
# Operator-started collection. Startup connects/records readiness but never homes,
# opens or activates the gripper. The on-site operator explicitly arms with r/n.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/config/jj-ur3.env"
exec /bin/bash "$root/scripts/teleop-jj.sh" \
    --guarded-teach --control-mode servoj --control-rate 10 \
    --servoj-lookahead .2 --servoj-gain 150 \
    --gripper-backend usb_modbus --gripper-serial-port "$UR3_GRIPPER_SERIAL_PORT" \
    --gripper-open-position "$UR3_GRIPPER_OPEN_POSITION" \
    --gripper-closed-position "$UR3_GRIPPER_CLOSED_POSITION" \
    --gripper-control-mode continuous --gripper-speed 30 --gripper-force 20 \
    --touch-scale 1 --touch-input-limit none \
    --save-depth true --save-commands "$@"
