#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>

namespace touch_sampling {

inline std::int64_t system_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}

inline std::int64_t steady_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

// A stationary device is valid. Freshness depends on successful hardware reads,
// never on numeric movement or on the ROS publisher's loop frequency.
template <typename T>
class HardwareSample {
 public:
  struct Snapshot {
    T value{};
    std::int64_t system_ns = 0;
    std::int64_t steady_ns = 0;
  };

  void update(const T &value, std::int64_t system_ns, std::int64_t steady_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    sample_.value = value;
    sample_.system_ns = system_ns;
    sample_.steady_ns = steady_ns;
    valid_ = true;
  }

  void invalidate() {
    std::lock_guard<std::mutex> lock(mutex_);
    valid_ = false;
  }

  bool read(Snapshot &output) {
    std::lock_guard<std::mutex> lock(mutex_);
    // Read the clock after locking: a hardware update during lock acquisition
    // must not look like a sample from the future.
    return copy_fresh(output, steady_now_ns());
  }

  bool read(Snapshot &output, std::int64_t now_steady_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    return copy_fresh(output, now_steady_ns);
  }

 private:
  bool copy_fresh(Snapshot &output, std::int64_t now_steady_ns) {
    const auto age = now_steady_ns - sample_.steady_ns;
    // Match the existing collector's 0.30 s freshness budget. This is a
    // host-sampling health check, not a measured physical stopping guarantee.
    if (!valid_ || age < 0 || age >= 300000000) {
      return false;
    }
    output = sample_;
    return true;
  }

  std::mutex mutex_;
  Snapshot sample_{};
  bool valid_ = false;
};

}  // namespace touch_sampling
