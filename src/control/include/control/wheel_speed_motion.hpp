#pragma once

#include <optional>

#include "control/imu_mount.hpp"
#include "control/reading_history.hpp"
#include "control/state_estimate.hpp"
#include "control/tilt_filter.hpp"

namespace control {

struct WheelSpeedMotionSettings
{
  double derivative_time_constant{};// [s] of the low-pass filter of the wheel speed before its change
  // The wheel speed is not the speed of the vehicle when it differs from the estimate's speed by more than the larger
  // of slip_threshold [m/s] and noise_deviations standard deviations of the difference, plus slip_ratio_threshold of
  // the speed.
  double slip_threshold{};
  double slip_ratio_threshold{};
  double noise_deviations{};
  double max_age{};// [s] at the time of the estimate, the newest wheel speed is no older than this

  auto operator==(const WheelSpeedMotionSettings&) const -> bool = default;
};

// The acceleration of base_link from the wheel speed, for the tilt filter: along the body, the change of the wheel
// speed; across it, the wheel speed times the yaw rate. Wheels that spin, lock or slide do not move with the vehicle,
// so there is no motion while the wheel speed and the estimate's speed differ at the time of the estimate. Without
// a recent wheel speed there is no motion.
class WheelSpeedMotion
{
public:
  explicit WheelSpeedMotion(const WheelSpeedMotionSettings& settings);

  void add(const Reading& wheel_speed);

  // The motion with `yaw_rate` [rad/s] from the gyro. Empty before two readings, without a recent reading and while the wheels slip.
  [[nodiscard]] auto motion(const StateEstimate& estimate, double yaw_rate) const -> std::optional<PlanarMotion>;

  void reset();

private:
  WheelSpeedMotionSettings settings_;
  YawAccelerationFilter derivative_;// the same low-passed derivative as the gyro's, here of the wheel speed
  ReadingHistory history_{ 1.0 };// [s] longer than the age of an estimate
  std::optional<Reading> latest_;
  double acceleration_{};
  int count_{};
};

}// namespace control
