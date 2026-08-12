#include <chrono>

#include <gtest/gtest.h>

#include "manus_revo3_retarget/canonical_watchdog.hpp"

namespace manus_revo3_retarget
{

TEST(CanonicalWatchdog, ExpiryRequiresAValidCanonicalFrame)
{
  CanonicalWatchdog watchdog;
  const auto start = CanonicalWatchdog::Clock::time_point{};
  EXPECT_FALSE(watchdog.expired(start + std::chrono::seconds(10), 0.25));

  watchdog.mark_valid(start);
  EXPECT_FALSE(watchdog.expired(start + std::chrono::milliseconds(249), 0.25));
  EXPECT_TRUE(watchdog.expired(start + std::chrono::milliseconds(250), 0.25));
}

TEST(CanonicalWatchdog, ANewFrameAndResetPreventStaleCarryover)
{
  CanonicalWatchdog watchdog;
  const auto start = CanonicalWatchdog::Clock::time_point{};
  watchdog.mark_valid(start);
  watchdog.mark_valid(start + std::chrono::milliseconds(200));
  EXPECT_FALSE(watchdog.expired(start + std::chrono::milliseconds(300), 0.25));
  watchdog.reset();
  EXPECT_FALSE(watchdog.expired(start + std::chrono::seconds(1), 0.25));
}

}  // namespace manus_revo3_retarget
