#include <chrono>
#include <limits>

#include <gtest/gtest.h>

#include "heartbeat_period.hpp"

using embodied_core::heartbeat_period;
using namespace std::chrono_literals;

TEST(HeartbeatPeriod, ConvertsFrequencyToWallTime)
{
  EXPECT_EQ(heartbeat_period(1.0), 1s);
  EXPECT_EQ(heartbeat_period(4.0), 250ms);
  EXPECT_EQ(heartbeat_period(0.5), 2s);
}

TEST(HeartbeatPeriod, RejectsInvalidOrUnrepresentablePeriods)
{
  using Limits = std::numeric_limits<double>;
  for (double hz : {0.0, -1.0, Limits::quiet_NaN(), Limits::infinity(), 1e-12, 2e9}) {
    EXPECT_THROW(heartbeat_period(hz), std::invalid_argument);
  }
}
