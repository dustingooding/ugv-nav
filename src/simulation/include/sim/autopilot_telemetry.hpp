#pragma once

#include <cstdint>

#include <Eigen/Geometry>

#include "control/imu_mount.hpp"
#include "control/vehicle_state.hpp"
#include "mavlink_link/codec.hpp"

namespace sim {

// [Hz] The rates of the telemetry streams of the autopilot (ArduPilot SRx_ stream rates).
struct TelemetryRates
{
  double heartbeat{ 1.0 };
  double attitude{ 50.0 };
  double imu{ 50.0 };
  double position{ 25.0 };
  double wheel_distance{ 10.0 };
  double servo_output{ 10.0 };
};

// What the autopilot measures at one instant, as its navigation filter gives it.
struct AutopilotSample
{
  double measured_at{};// [s] time of the measurement, which stamps the messages
  control::VehicleState state;
  double lateral_velocity{};// [m/s] ground velocity across the heading, positive to the left
  control::MountedImuReading imu;
  double wheel_distance{};// [m] rolled since boot
  double steering{};// steering output of the autopilot, −1 to 1, positive to the left
  double throttle{};// throttle output of the autopilot, −1 (full brake) to 1 (full drive)
};

// The autopilot side of the telemetry: encodes each stream as MAVLink v2 frames when it is due.
class AutopilotTelemetry
{
public:
  AutopilotTelemetry(TelemetryRates rates, Eigen::Isometry3d imu_mount);

  // True when a message is due at `time` [s].
  [[nodiscard]] auto any_due(double time) const -> bool;
  // Appends to `out` the messages that are due at `time` [s], each from `sample` and stamped with its time.
  void publish(double time, const AutopilotSample& sample, mavlink_link::Bytes& out);
  void reset();

private:
  struct Stream
  {
    double rate{};
    std::int64_t sent{};
    [[nodiscard]] auto is_due(double time) const -> bool;
    // True when the stream is due at `time`, and counts it as sent.
    auto due(double time) -> bool;
  };

  mavlink_link::Encoder encoder_{ mavlink_link::autopilot_endpoint };
  Eigen::Isometry3d imu_mount_;
  Stream heartbeat_;
  Stream attitude_;
  Stream imu_;
  Stream position_;
  Stream wheel_distance_;
  Stream servo_output_;
};

}// namespace sim
