#!/usr/bin/env bash
# Install downloaded vendor payloads locally without running global installers.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
python3 - <<'CHECK'
from pathlib import Path
import hashlib
for name, expected in {
    'libncurses5.deb': '58da01991712c6856af0658dc5e9cb533c1a6854ab950055ade185e35bc9c276',
    'libtinfo5.deb': '4df4288404108f1a156d014e8764a064e977e34e6d44931ab60451694c03c90d',
}.items():
    assert hashlib.sha256((Path('.runtime/vendor') / name).read_bytes()).hexdigest() == expected, name
CHECK
sdk="$root/.runtime/vendor/openhaptics_3.4-0-developer-edition-amd64"
driver="$root/.runtime/vendor/TouchDriver2022_04_04"
prefix="$root/.runtime/haptics"
mkdir -p "$prefix/include" "$prefix/lib" "$prefix/bin" "$prefix/config" "$prefix/compat"
cp -a "$sdk/usr/include/." "$prefix/include/"
cp -a "$sdk/usr/lib/." "$prefix/lib/"
cp -a "$driver/usr/lib/." "$prefix/lib/"
cp -a "$driver/bin/Touch_Setup" "$driver/bin/Touch_Diagnostic" "$prefix/bin/"
for library in HD HL QH QHGLUTWrapper; do
    ln -sfn "lib${library}.so.3.4.0" "$prefix/lib/lib${library}.so"
    ln -sfn "lib${library}.so.3.4.0" "$prefix/lib/lib${library}.so.3.4"
done
dpkg-deb -x .runtime/vendor/libncurses5.deb "$prefix/compat"
dpkg-deb -x .runtime/vendor/libtinfo5.deb "$prefix/compat"
# SDK examples/resources remain in vendor payload.
echo "Installed OpenHaptics 3.4 + TouchDriver2022_04_04 into $prefix"
