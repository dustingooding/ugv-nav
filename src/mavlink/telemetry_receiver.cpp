#include "mavlink_link/telemetry_receiver.hpp"

#include <cmath>

namespace mavlink_link {

TelemetryReceiver::TelemetryReceiver(Eigen::Isometry3d imu_mount, double yaw_acceleration_time_constant)
  : imu_mount_{ imu_mount }, yaw_acceleration_time_constant_{ yaw_acceleration_time_constant },
    yaw_acceleration_filter_{ yaw_acceleration_time_constant }
{}

void TelemetryReceiver::receive(std::span<const std::uint8_t> bytes)
{
  messages_.clear();
  parser_.push(bytes, messages_);
  for (const auto& message : messages_) { apply(message); }
}

void TelemetryReceiver::apply(const mavlink_message_t& message)
{
  if (auto attitude = decode_attitude(message)) {
    attitude_ = attitude;
  } else if (auto position = decode_local_position(message)) {
    position_ = position;
  } else if (auto imu = decode_scaled_imu(message)) {
    if (imu_) {
      const double dt = imu->time - imu_->time;
      if (dt > 0.0) {
        yaw_acceleration_ = yaw_acceleration_filter_.update(
          (imu_mount_.linear() * imu->sample.angular_rate).z(), dt);
      }
    }
    imu_ = imu;
  } else if (auto wheels = decode_wheel_distance(message)) {
    if (wheel_distance_ and wheels->time > wheel_distance_->time) {
      wheel_speed_ = (wheels->sample - wheel_distance_->sample) / (wheels->time - wheel_distance_->time);
    }
    wheel_distance_ = wheels;
  } else if (auto servos = decode_servo_output(message)) {
    servos_ = servos->sample;
  }
}

auto TelemetryReceiver::measurement() const -> CompanionMeasurement
{
  CompanionMeasurement measurement;
  measurement.wheel_speed = wheel_speed_;
  if (servos_) {
    measurement.steering = servos_->steering;
    measurement.throttle = servos_->throttle;
  }
  if (position_ and attitude_) {
    const auto& position = position_->sample;
    const double yaw = attitude_->sample.yaw;
    measurement.state = control::VehicleState{ .x = position.x,
      .y = position.y,
      .yaw = yaw,
      .speed = position.velocity_east * std::cos(yaw) + position.velocity_north * std::sin(yaw) };
    measurement.measured_at = position_->time;
  }
  if (imu_ and attitude_) {
    measurement.imu = mounted_reading(imu_->sample, attitude_->sample, imu_mount_);
    measurement.yaw_acceleration = yaw_acceleration_;
  }
  return measurement;
}

void TelemetryReceiver::reset()
{
  attitude_.reset();
  position_.reset();
  imu_.reset();
  wheel_distance_.reset();
  wheel_speed_.reset();
  servos_.reset();
  yaw_acceleration_filter_ = control::YawAccelerationFilter{ yaw_acceleration_time_constant_ };
  yaw_acceleration_ = 0.0;
}

}// namespace mavlink_link
