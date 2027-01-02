#pragma once

#include <concepts>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include "control/drive_command.hpp"
#include "control/guided_drive.hpp"
#include "control/sensor_spec.hpp"
#include "control/state_estimate.hpp"
#include "mavlink_link/autopilot_estimate.hpp"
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
  control::ClockModel autopilot_clock{};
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
  // Companion side: the estimate from `measurement`, on the clock of the companion. Empty before the clocks agree.
  auto estimate(const mavlink_link::CompanionMeasurement& measurement) -> std::optional<control::StateEstimate>;
  // Companion side: a time request as a frame, when one is due at `time` [s].
  auto time_request(double time) -> std::optional<mavlink_link::Bytes>;
  // Companion side: the guided setpoint as a frame, stamped with `time` [s].
  auto transmit(const control::GuidedCommand& command, double time) -> mavlink_link::Bytes;
  // Autopilot side: the setpoint that a frame carries that arrives at `time` [s], as ArduRover reads it. The autopilot
  // answers a time request at once.
  auto deliver(const mavlink_link::Bytes& frame, double time) -> std::optional<control::GuidedCommand>;

  // [m/s²] The drive of a throttle output of the autopilot, on the body: what the autopilot commands, before the lag of
  // the drive. In reverse, a negative throttle drives and a positive one brakes.
  [[nodiscard]] auto drive(double throttle_output, control::TravelDirection direction) const -> double
  {
    const bool brakes = control::sign_of(direction) * throttle_output < 0.0;
    return throttle_output * (brakes ? params_.max_deceleration : params_.max_acceleration);
  }
  [[nodiscard]] auto params() const -> const MavlinkLinkParams& { return params_; }
  [[nodiscard]] auto estimate_settings() const -> const mavlink_link::AutopilotEstimateSettings&
  {
    return estimate_adapter_.settings();
  }
  // [ms] Thread CPU time of the companion side (parse and encode) since the last call to receive.
  [[nodiscard]] auto companion_cpu_ms() const -> double { return companion_cpu_ms_; }
  // The count of frames that failed their checksum at the companion and at the autopilot.
  [[nodiscard]] auto dropped_frames() const -> std::uint64_t;
  void reset();

private:
  // Bytes on the wire, with the time of their arrival, as the receiving thread of a companion dates them.
  struct Arrival
  {
    double time{};// [s]
    mavlink_link::Bytes bytes{};
  };

  MavlinkLinkParams params_;
  AutopilotTelemetry telemetry_;
  std::vector<Arrival> to_companion_;
  mavlink_link::TelemetryReceiver receiver_;
  mavlink_link::AutopilotEstimateAdapter estimate_adapter_;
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
