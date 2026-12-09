#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 24.04 ]] || { echo 'Requires Ubuntu 24.04'; exit 1; }
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo 'Install ROS 2 Jazzy first'; exit 1; }
if [[ ! -x "$root/.venv/bin/python" ]]; then
    /usr/bin/python3 -m venv "$root/.venv"
fi
"$root/.venv/bin/python" -m pip --version >/dev/null || {
    echo 'venv has no pip. Install python3.12-venv or bootstrap pip inside .venv.' >&2
    exit 1
}
requirements="$root/requirements-ubuntu24.txt"
[[ ! -f "$root/requirements-ubuntu24.lock.txt" ]] || requirements="$root/requirements-ubuntu24.lock.txt"
"$root/.venv/bin/python" -m pip install -r "$requirements"
bash "$root/scripts/build-ros.sh"
source "$root/scripts/activate.sh"
python "$root/scripts/check-env.py"
