#!/usr/bin/env bash
# Source this file; environment changes apply only to this shell.
_ur3_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f /opt/ros/jazzy/setup.bash || ! -x "$_ur3_root/.venv/bin/python" ]]; then
    echo "Missing ROS Jazzy or project .venv" >&2
    return 1
fi
source /opt/ros/jazzy/setup.bash
source "$_ur3_root/.venv/bin/activate"
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID="${UR3_ROS_DOMAIN_ID:-73}"
export ROS_LOG_DIR="$_ur3_root/.runtime/ros/log"
mkdir -p "$ROS_LOG_DIR"
if [[ -f "$_ur3_root/.runtime/ros/install/setup.bash" ]]; then
    source "$_ur3_root/.runtime/ros/install/setup.bash"
fi
if [[ -d "$_ur3_root/.runtime/haptics/lib" ]]; then
    export OPENHAPTICS_ROOT="$_ur3_root/.runtime/haptics"
    export OH_SDK_BASE="$_ur3_root/.runtime/vendor/openhaptics_3.4-0-developer-edition-amd64/opt/OpenHaptics/Developer/3.4-0"
    export GTDD_HOME="$_ur3_root/.runtime/haptics/config"
    export PATH="$OPENHAPTICS_ROOT/bin:$PATH"
    export LD_LIBRARY_PATH="$OPENHAPTICS_ROOT/lib:$OPENHAPTICS_ROOT/compat/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
unset _ur3_root
