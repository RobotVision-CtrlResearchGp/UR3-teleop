"""Compile/run the production sample buffer offline; no ROS or haptic device."""
from pathlib import Path
import json
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
cache = ROOT/'.runtime/touch-checks'
cache.mkdir(parents=True, exist_ok=True)
source = r'''
#include "hardware_sample.hpp"
#include <atomic>
#include <cassert>
#include <thread>
struct Value { int x = 0; int y = 0; };
int main() {
  touch_sampling::HardwareSample<Value> buffer;
  touch_sampling::HardwareSample<Value>::Snapshot snapshot;
  assert(!buffer.read(snapshot, 100)); // No uninitialised startup publication.
  Value value; value.x = 42; value.y = -42;
  buffer.update(value, 1000000000, 1000000000);
  assert(buffer.read(snapshot, 1100000000));
  assert(snapshot.value.x == 42 && snapshot.system_ns == 1000000000);
  assert(buffer.read(snapshot, 1200000000));
  assert(snapshot.system_ns == 1000000000); // Reading never refreshes the stamp.
  assert(!buffer.read(snapshot, 1300000000)); // Existing 300 ms budget.
  assert(!buffer.read(snapshot, 999999999));
  buffer.update(value, 2000000000, 2000000000); // Stationary but freshly sampled.
  assert(buffer.read(snapshot, 2000000001));
  assert(snapshot.system_ns == 2000000000);
  buffer.invalidate(); // HD error must invalidate even a recent frame.
  assert(!buffer.read(snapshot, 2000000002));
  buffer.update(value, 3000000000, 3000000000);
  assert(buffer.read(snapshot, 3000000001));
  std::atomic<bool> done{false};
  std::thread writer([&] {
    for (int i = 0; i < 10000; ++i) {
      Value next; next.x = i; next.y = -i;
      buffer.update(next, 4000000000, 4000000000);
    }
    done = true;
  });
  while (!done) {
    if (buffer.read(snapshot, 4000000001)) {
      assert(snapshot.value.x == -snapshot.value.y); // Atomic whole-frame copy.
    }
  }
  writer.join();
  assert(buffer.read(snapshot, 4000000001));
  assert(snapshot.value.x == 9999);
  buffer.update(value, touch_sampling::system_now_ns(), touch_sampling::steady_now_ns());
  assert(buffer.read(snapshot)); // Runtime reads its clock inside the lock.
}
'''
with tempfile.TemporaryDirectory(dir=cache) as directory:
    path = Path(directory)
    (path/'check.cpp').write_text(source)
    subprocess.run(['g++', '-std=c++14', '-Wall', '-Wextra', '-Werror', '-pthread',
                    '-I'+str(ROOT/'Geomagic_Touch_ROS_Drivers-hydro-devel/omni_common/src'),
                    str(path/'check.cpp'), '-o', str(path/'check')], check=True)
    subprocess.run([str(path/'check')], check=True)
print(json.dumps(dict(passed=True, scope='Offline production C++ sample buffer; no hardware',
    checks=['No startup sample', 'Hardware acquisition timestamp preserved',
            'Old/future sample rejected', 'Stationary fresh sample accepted',
            'HD error invalidates recent sample', 'New hardware sample recovers',
            'Concurrent sample copy remains consistent']), indent=2))
