#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/scripts/activate.sh"
packages=(omni_msgs omni_description)
if [[ "${1:-}" == "--with-haptics" ]]; then
    if [[ ! -f "${OPENHAPTICS_ROOT:-/opt/OpenHaptics}/include/HD/hd.h" && ! -f /usr/include/HD/hd.h ]]; then
        echo "OpenHaptics SDK missing: install vendor HD/HDU headers and libraries first." >&2
        exit 1
    fi
    packages+=(omni_common)
fi
src="$root/Geomagic_Touch_ROS_Drivers-hydro-devel"
# Explicit paths avoid all upstream committed build/install artifacts.
colcon --log-base "$root/.runtime/ros/log/build" build \
    --paths "$src/omni_msgs" "$src/omni_description" "$src/omni_common" \
    --packages-select "${packages[@]}" \
    --build-base "$root/.runtime/ros/build" \
    --install-base "$root/.runtime/ros/install" \
    --executor sequential \
    --cmake-args -DPython3_EXECUTABLE="$root/.venv/bin/python" \
                 -DCMAKE_PREFIX_PATH="${OPENHAPTICS_ROOT:-/opt/OpenHaptics}"
