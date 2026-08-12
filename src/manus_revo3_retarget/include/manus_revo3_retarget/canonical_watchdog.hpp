#pragma once

#include <chrono>

namespace manus_revo3_retarget
{

class CanonicalWatchdog
{
public:
  using Clock = std::chrono::steady_clock;

  void mark_valid(const Clock::time_point & time)
  {
    last_valid_time_ = time;
    has_valid_time_ = true;
  }

  void reset()
  {
    has_valid_time_ = false;
  }

  bool expired(const Clock::time_point & now, double timeout_s) const
  {
    if (!has_valid_time_ || timeout_s <= 0.0) {
      return false;
    }
    return std::chrono::duration<double>(now - last_valid_time_).count() >= timeout_s;
  }

private:
  Clock::time_point last_valid_time_{};
  bool has_valid_time_{false};
};

}  // namespace manus_revo3_retarget
