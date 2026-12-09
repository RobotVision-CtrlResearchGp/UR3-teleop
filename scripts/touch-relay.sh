#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
logfile="$root/.runtime/ros/touch-relay.log"
unit=ur3-touch-relay.service
case "${1:-status}" in
    start)
        if systemctl --user is-active --quiet "$unit"; then
            echo 'Touch relay already running'
            exit 0
        fi
        mkdir -p "$root/.runtime/ros"
        systemd-run --user --collect --unit="$unit" \
            --property="WorkingDirectory=$root" \
            --property="StandardOutput=append:$logfile" --property="StandardError=append:$logfile" \
            --setenv="TOUCH_SOURCE_DOMAIN=${TOUCH_SOURCE_DOMAIN:-0}" \
            --setenv="UR3_ROS_DOMAIN_ID=${UR3_ROS_DOMAIN_ID:-73}" \
            /bin/bash "$root/scripts/touch-relay.sh" run
        echo "Touch relay started; log: $logfile"
        ;;
    run)
        source scripts/activate-isaac.sh
        exec "$root/.venv/bin/python" -u isaac/touch_relay.py \
            --source-domain "${TOUCH_SOURCE_DOMAIN:-0}" --destination-domain "${UR3_ROS_DOMAIN_ID:-73}"
        ;;
    stop)
        systemctl --user stop "$unit"
        ;;
    status)
        systemctl --user is-active "$unit" || true
        [[ ! -f "$logfile" ]] || tail -3 "$logfile"
        ;;
    *) echo 'Usage: bash scripts/touch-relay.sh {start|stop|status}'; exit 2 ;;
esac
