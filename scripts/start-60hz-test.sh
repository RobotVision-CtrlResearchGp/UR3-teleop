#!/usr/bin/env bash
# One desktop/terminal entry for the decoupled collector and operator CLI.
set -Ee -o pipefail
test_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$test_root"
test_action="${1:-hardware}"
if [[ "$test_action" == --check || "$test_action" == --help || "$test_action" == -h ]]; then
    exec /usr/bin/python3 "$test_root/scripts/run-60hz-test.py" "$@"
fi
source "$test_root/scripts/activate-jj.sh"
test_status=0
"${UR3_RELEASE_PYTHON:-$test_root/.runtime/smooth-trial-venv/bin/python}" \
    "$test_root/scripts/run-60hz-test.py" "$@" || test_status=$?
if [[ -t 0 ]]; then
    read -r -p '测试已退出，按回车关闭窗口…' _test_reply || true
fi
exit "$test_status"
