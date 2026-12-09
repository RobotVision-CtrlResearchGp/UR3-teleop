#!/usr/bin/env bash
# Receive feedback and publish a visualization input. Does not start teleoperation.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/scripts/activate-jj.sh"
cd "$root"
exec python scripts/read-ur3-feedback.py --host "$UR3_ROBOT_IP" --ros "$@"
