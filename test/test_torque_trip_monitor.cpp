#include <chrono>

#include "gtest/gtest.h"
#include "cubemars_hardware/torque_trip_monitor.hpp"

using namespace std::chrono_literals;

namespace cubemars_hardware
{
namespace
{
TEST(TorqueTripMonitorTest, IgnoresSingleSampleSpike)
{
  TorqueTripMonitor monitor;
  const auto start = TorqueTripMonitor::Clock::now();

  EXPECT_EQ(
    monitor.update(9.0, 8.3, 20.0, start, 5s, 40ms),
    TorqueTripMonitor::Trip::NONE);
  EXPECT_EQ(
    monitor.update(7.0, 8.3, 20.0, start + 20ms, 5s, 40ms),
    TorqueTripMonitor::Trip::NONE);
  EXPECT_EQ(
    monitor.update(9.0, 8.3, 20.0, start + 6s, 5s, 40ms),
    TorqueTripMonitor::Trip::NONE);
}

TEST(TorqueTripMonitorTest, TripsAfterContinuousLimitPersists)
{
  TorqueTripMonitor monitor;
  const auto start = TorqueTripMonitor::Clock::now();

  EXPECT_EQ(
    monitor.update(9.0, 8.3, 20.0, start, 5s, 40ms),
    TorqueTripMonitor::Trip::NONE);
  EXPECT_EQ(
    monitor.update(9.0, 8.3, 20.0, start + 5s, 5s, 40ms),
    TorqueTripMonitor::Trip::CONTINUOUS);
}

TEST(TorqueTripMonitorTest, TripsAfterPeakLimitPersists)
{
  TorqueTripMonitor monitor;
  const auto start = TorqueTripMonitor::Clock::now();

  EXPECT_EQ(
    monitor.update(21.0, 8.3, 20.0, start, 5s, 40ms),
    TorqueTripMonitor::Trip::NONE);
  EXPECT_EQ(
    monitor.update(21.0, 8.3, 20.0, start + 40ms, 5s, 40ms),
    TorqueTripMonitor::Trip::PEAK);
}

TEST(TorqueTripMonitorTest, HysteresisResetsPendingContinuousTrip)
{
  TorqueTripMonitor monitor;
  const auto start = TorqueTripMonitor::Clock::now();

  EXPECT_EQ(
    monitor.update(9.0, 8.3, 20.0, start, 5s, 40ms),
    TorqueTripMonitor::Trip::NONE);
  EXPECT_EQ(
    monitor.update(7.8, 8.3, 20.0, start + 2s, 5s, 40ms),
    TorqueTripMonitor::Trip::NONE);
  EXPECT_EQ(
    monitor.update(9.0, 8.3, 20.0, start + 6s, 5s, 40ms),
    TorqueTripMonitor::Trip::NONE);
}
}  // namespace
}  // namespace cubemars_hardware
