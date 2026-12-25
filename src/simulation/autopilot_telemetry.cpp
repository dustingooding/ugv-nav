#include "sim/autopilot_telemetry.hpp"

#include <cmath>

namespace sim {

AutopilotTelemetry::AutopilotTelemetry(TelemetryRates rates,
  Eigen::Isometry3d imu_mount,
  const control::ClockModel& clock)
  : imu_mount_{ imu_mount }, clock_{ clock }, heartbeat_{ .rate = rates.heartbeat }, attitude_{ .rate = rates.attitude },
    imu_{ .rate = rates.imu }, position_{ .rate = rates.position }, wheel_distance_{ .rate = rates.wheel_distance },
    servo_output_{ .rate = rates.servo_output }, filter_status_{ .rate = rates.filter_status },
    gnss_status_{ .rate = rates.gnss_status }
{}

namespace {
  constexpr double time_tolerance{ 1e-9 };
}

auto AutopilotTelemetry::Stream::is_due(double time) const -> bool
{
  return rate > 0.0 and time + time_tolerance >= static_cast<double>(sent) / rate;
}

auto AutopilotTelemetry::Stream::due(double time) -> bool
{
  if (not is_due(time)) { return false; }
  // A stream that fell behind sends once and skips the instants that it missed.
  sent = static_cast<std::int64_t>(std::floor((time + time_tolerance) * rate)) + 1;
  return true;
}

auto AutopilotTelemetry::any_due(double time) const -> bool
{
  return heartbeat_.is_due(time) or attitude_.is_due(time) or imu_.is_due(time) or position_.is_due(time)
         or wheel_distance_.is_due(time) or servo_output_.is_due(time) or filter_status_.is_due(time)
         or gnss_status_.is_due(time);
}

void AutopilotTelemetry::publish(double time, const AutopilotSample& sample, mavlink_link::Bytes& out)
{
  const double measured_at = clock_.stamp(sample.measured_at);
  const auto boot_ms = mavlink_link::boot_time_ms(measured_at);
  if (heartbeat_.due(time)) { encoder_.heartbeat(out); }
  if (attitude_.due(time)) {
    encoder_.attitude({ .yaw = sample.state.yaw,
                        .yaw_rate = (imu_mount_.linear() * sample.imu.angular_rate).z(),
                        .longitudinal_gravity = sample.imu.longitudinal_gravity,
                        .lateral_gravity = sample.imu.lateral_gravity,
                        .normal_gravity = sample.imu.normal_gravity },
      boot_ms,
      out);
  }
  if (imu_.due(time)) { encoder_.scaled_imu(mavlink_link::imu_sample(sample.imu, imu_mount_), boot_ms, out); }
  if (position_.due(time)) {
    const double cosine = std::cos(sample.state.yaw);
    const double sine = std::sin(sample.state.yaw);
    encoder_.local_position({ .x = sample.state.x,
                              .y = sample.state.y,
                              .velocity_east = sample.state.speed * cosine - sample.lateral_velocity * sine,
                              .velocity_north = sample.state.speed * sine + sample.lateral_velocity * cosine },
      boot_ms,
      out);
  }
  if (wheel_distance_.due(time)) { encoder_.wheel_distance(sample.wheel_distance, measured_at, out); }
  if (servo_output_.due(time)) {
    encoder_.servo_output({ .steering = sample.steering, .throttle = sample.throttle }, measured_at, out);
  }
  if (filter_status_.due(time)) { encoder_.filter_status(sample.health.filter, out); }
  if (gnss_status_.due(time)) { encoder_.gnss_status(sample.health.gnss, clock_.stamp(sample.health.fix_time), out); }
}

void AutopilotTelemetry::answer(const mavlink_link::TimeSyncSample& request, double time, mavlink_link::Bytes& out)
{
  encoder_.time_sync({ .answered_ns = std::llround(clock_.stamp(time) * 1e9), .asked_ns = request.asked_ns }, out);
}

void AutopilotTelemetry::reset()
{
  for (auto* stream : { &heartbeat_,
         &attitude_,
         &imu_,
         &position_,
         &wheel_distance_,
         &servo_output_,
         &filter_status_,
         &gnss_status_ }) {
    stream->sent = 0;
  }
}

}// namespace sim
