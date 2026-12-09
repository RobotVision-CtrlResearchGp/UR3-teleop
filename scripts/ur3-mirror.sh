#!/usr/bin/env bash
# Only receives physical robot feedback. Services below control virtual mode only.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
unit=ur3-feedback-mirror.service
case "${1:-}" in
    start)
        mkdir -p .runtime/feedback
        bash scripts/isaac-ur3.sh mirror
        if ! systemctl --user is-active --quiet "$unit"; then
            systemd-run --user --unit="$unit" --collect \
                --property="WorkingDirectory=$root" \
                --property="StandardOutput=append:$root/.runtime/feedback/mirror.log" \
                --property="StandardError=append:$root/.runtime/feedback/mirror.log" \
                /bin/bash "$root/scripts/ur3-feedback.sh" --seconds 0
        fi
        ;;
    stop)
        systemctl --user stop "$unit"
        # No physical stop command is sent. The virtual scene detects STALE.
        ;;
    status) systemctl --user status "$unit" --no-pager ;;
    check|check-stale)
        source scripts/activate-isaac.sh
        if [[ "$1" == check-stale ]]; then
            exec python isaac/check_mirror.py --expect-stale
        fi
        exec python isaac/check_mirror.py
        ;;
    *) echo 'Usage: bash scripts/ur3-mirror.sh {start|stop|status|check|check-stale}'; exit 2 ;;
esac
