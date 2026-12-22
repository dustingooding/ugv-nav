#include "control/wheel_speed_motion.hpp"

#include <algorithm>
#include <cmath>

namespace control {

WheelSpeedMotion::WheelSpeedMotion(const WheelSpeedMotionSettings& settings)
  : settings_{ settings }, derivative_{ settings.derivative_time_constant }
{}

void WheelSpeedMotion::add(const Reading& wheel_speed)
{
  const double dt = latest_ ? wheel_speed.measured_at - latest_->measured_at : 0.0;
  if (latest_ and dt <= 0.0) { return; }
  acceleration_ = derivative_.update(wheel_speed.value, dt);
  history_.add(wheel_speed);
  latest_ = wheel_speed;
  ++count_;
}

auto WheelSpeedMotion::motion(const StateEstimate& estimate, double yaw_rate) const -> std::optional<PlanarMotion>
{
  if (count_ < 2 or estimate.valid_at - latest_->measured_at > settings_.max_age) { return std::nullopt; }
  const auto at_estimate = history_.at(estimate.valid_at);
  if (not at_estimate) { return std::nullopt; }
  const double speed = estimate.state.speed;
  const double difference = std::abs(at_estimate->value - speed);
  const double deviation = std::hypot(at_estimate->standard_deviation, std::sqrt(estimate.speed_variance));
  const double threshold = std::max(settings_.slip_threshold, settings_.noise_deviations * deviation)
                           + settings_.slip_ratio_threshold * std::abs(speed);
  if (difference > threshold) { return std::nullopt; }
  return PlanarMotion{ .longitudinal_acceleration = acceleration_, .lateral_acceleration = latest_->value * yaw_rate };
}

void WheelSpeedMotion::reset()
{
  derivative_.reset();
  history_.reset();
  latest_.reset();
  acceleration_ = 0.0;
  count_ = 0;
}

}// namespace control
