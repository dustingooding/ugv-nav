#pragma once

#include <optional>
#include <span>
#include <vector>

#include "control/imu_mount.hpp"
#include "control/vehicle_state.hpp"
#include "mavlink_link/autopilot_clock.hpp"
#include "mavlink_link/codec.hpp"

namespace mavlink_link {

// What the companion knows of the vehicle from the latest telemetry.
struct CompanionMeasurement
{
  // Position and speed from LOCAL_POSITION_NED, heading from ATTITUDE. The speed is the ground velocity along the
  // heading. Nothing until both have arrived.
  std::optional<control::VehicleState> state;
  Eigen::Vector2d velocity{ Eigen::Vector2d::Zero() };// [m/s] of the ground, east and north
  double measured_at{};// [s] boot time of the position
  // The health of the autopilot's filter, with the newest boot time of the telemetry when it arrived.
  std::optional<Timed<FilterStatusSample>> filter;
  std::optional<Timed<GnssStatusSample>> gnss;// with the time of the last fix
  // The IMU at its mount, with gravity taken out by the latest attitude.
  std::optional<control::MountedImuReading> imu;
  double yaw_acceleration{};// [rad/s²] filtered derivative of the gyro yaw rate
  // [m/s] The change of the wheel distance between the last two WHEEL_DISTANCE messages.
  std::optional<double> wheel_speed;
  // The steering and the throttle outputs of the autopilot (−1 to 1), from its servos.
  std::optional<double> steering;
  std::optional<double> throttle;
};

// The companion side of the telemetry: parses the stream of the autopilot and keeps the latest of each message.
class TelemetryReceiver
{
public:
  // `imu_mount` is the pose of the IMU of the autopilot in base_link.
  explicit TelemetryReceiver(Eigen::Isometry3d imu_mount, double yaw_acceleration_time_constant = 0.03);

  // Bytes that arrived at the local time `arrived_at` [s].
  void receive(std::span<const std::uint8_t> bytes, double arrived_at = 0.0);
  [[nodiscard]] auto measurement() const -> CompanionMeasurement;
  [[nodiscard]] auto parser() const -> const Parser& { return parser_; }
  // The clock of the autopilot, from the answers to its time requests.
  [[nodiscard]] auto clock() -> AutopilotClock& { return clock_; }
  [[nodiscard]] auto clock() const -> const AutopilotClock& { return clock_; }
  void reset();

private:
  void apply(const mavlink_message_t& message, double arrived_at);
  // [s] The newest boot time of the position and the attitude.
  [[nodiscard]] auto newest_stamp() const -> double;

  Eigen::Isometry3d imu_mount_;
  double yaw_acceleration_time_constant_;
  Parser parser_;
  std::vector<mavlink_message_t> messages_;
  std::optional<Timed<AttitudeSample>> attitude_;
  std::optional<Timed<LocalPositionSample>> position_;
  std::optional<Timed<ImuSample>> imu_;
  std::optional<Timed<double>> wheel_distance_;
  std::optional<double> wheel_speed_;
  std::optional<ServoSample> servos_;
  std::optional<Timed<FilterStatusSample>> filter_;
  std::optional<Timed<GnssStatusSample>> gnss_;
  AutopilotClock clock_;
  control::YawAccelerationFilter yaw_acceleration_filter_;
  double yaw_acceleration_{};
};

}// namespace mavlink_link
