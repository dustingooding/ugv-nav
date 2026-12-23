#pragma once

#include <concepts>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include "control/guided_drive.hpp"
#include "mavlink_link/codec.hpp"
#include "mavlink_link/telemetry_receiver.hpp"
#include "sim/autopilot_telemetry.hpp"

namespace sim {

// No link: the controller reads the sensors of the simulation, and the plant takes the drive command as it is.
struct DirectLink
{
};

struct MavlinkLinkParams
{
  TelemetryRates rates{};
  Eigen::Isometry3d imu_mount{ Eigen::Isometry3d::Identity() };// the IMU of the autopilot, in base_link
  double max_acceleration{};// [m/s²] drive at full throttle
  double max_deceleration{};// [m/s²] braking at full negative throttle
  double yaw_acceleration_time_constant{ 0.03 };// [s] the companion's filter of the gyro yaw rate
};

// A companion computer and an ArduRover autopilot that exchange MAVLink v2 frames in memory, with no transport. The
// autopilot streams its telemetry, and the companion parses it into what the controller measures. The companion sends
// each guided setpoint as a frame, and the autopilot parses the frame when it arrives.
class MavlinkGuidedLink
{
public:
  explicit MavlinkGuidedLink(MavlinkLinkParams params);

  // Autopilot side: true when a telemetry message is due at `time` [s].
  [[nodiscard]] auto telemetry_due(double time) const -> bool { return telemetry_.any_due(time); }
  // Autopilot side: sends the messages that are due at `time`, from `sample`.
  void publish(double time, const AutopilotSample& sample);
  // Companion side: parses the telemetry that arrived since the last call.
  auto receive() -> mavlink_link::CompanionMeasurement;
  // Companion side: the guided setpoint as a frame, stamped with `time` [s].
  auto transmit(const control::GuidedCommand& command, double time) -> mavlink_link::Bytes;
  // Autopilot side: the setpoint that an arriving frame carries, as ArduRover reads it.
  auto deliver(const mavlink_link::Bytes& frame) -> std::optional<control::GuidedCommand>;

  // [m/s²] The drive of a throttle output of the autopilot: what the autopilot commands, before the lag of the drive.
  [[nodiscard]] auto drive(double throttle_output) const -> double
  {
    return throttle_output >= 0.0 ? throttle_output * params_.max_acceleration
                                  : throttle_output * params_.max_deceleration;
  }
  [[nodiscard]] auto params() const -> const MavlinkLinkParams& { return params_; }
  // [ms] Thread CPU time of the companion side (parse and encode) since the last call to receive.
  [[nodiscard]] auto companion_cpu_ms() const -> double { return companion_cpu_ms_; }
  // The count of frames that failed their checksum at the companion and at the autopilot.
  [[nodiscard]] auto dropped_frames() const -> std::uint64_t;
  void reset();

private:
  MavlinkLinkParams params_;
  AutopilotTelemetry telemetry_;
  mavlink_link::Bytes to_companion_;
  mavlink_link::TelemetryReceiver receiver_;
  mavlink_link::Encoder companion_{ mavlink_link::companion_endpoint };
  mavlink_link::Parser autopilot_parser_;
  std::vector<mavlink_message_t> messages_;
  double companion_cpu_ms_{};
};

// A link that takes CPU time of the companion.
template<typename Link>
concept TakesCompanionTime = requires(const Link& link) {
  { link.companion_cpu_ms() } -> std::same_as<double>;
};

static_assert(TakesCompanionTime<MavlinkGuidedLink>);
static_assert(not TakesCompanionTime<DirectLink>);

}// namespace sim
