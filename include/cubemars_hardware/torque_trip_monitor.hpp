#ifndef CUBEMARS_HARDWARE__TORQUE_TRIP_MONITOR_HPP_
#define CUBEMARS_HARDWARE__TORQUE_TRIP_MONITOR_HPP_

#include <chrono>
#include <cmath>
#include <optional>

namespace cubemars_hardware
{

class TorqueTripMonitor
{
public:
  using Clock = std::chrono::steady_clock;

  enum class Trip
  {
    NONE,
    CONTINUOUS,
    PEAK
  };

  Trip update(
    double measured_torque,
    double continuous_limit,
    double peak_limit,
    Clock::time_point now,
    std::chrono::milliseconds continuous_duration,
    std::chrono::milliseconds peak_duration)
  {
    const double absolute_torque = std::abs(measured_torque);
    update_timer(absolute_torque, continuous_limit, now, continuous_since_);
    update_timer(absolute_torque, peak_limit, now, peak_since_);

    if (peak_since_ && now - *peak_since_ >= peak_duration) {
      return Trip::PEAK;
    }
    if (continuous_since_ && now - *continuous_since_ >= continuous_duration) {
      return Trip::CONTINUOUS;
    }
    return Trip::NONE;
  }

  void reset()
  {
    continuous_since_.reset();
    peak_since_.reset();
  }

private:
  static constexpr double kResetRatio = 0.95;

  static void update_timer(
    double absolute_torque,
    double limit,
    Clock::time_point now,
    std::optional<Clock::time_point> & exceeded_since)
  {
    if (absolute_torque > limit) {
      if (!exceeded_since) {
        exceeded_since = now;
      }
    } else if (absolute_torque < limit * kResetRatio) {
      exceeded_since.reset();
    }
  }

  std::optional<Clock::time_point> continuous_since_;
  std::optional<Clock::time_point> peak_since_;
};

}  // namespace cubemars_hardware

#endif  // CUBEMARS_HARDWARE__TORQUE_TRIP_MONITOR_HPP_
