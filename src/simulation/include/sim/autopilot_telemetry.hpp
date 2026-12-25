#pragma once

#include <cstdint>

#include <Eigen/Geometry>

#include "control/imu_mount.hpp"
#include "control/vehicle_state.hpp"
#include "control/sensor_spec.hpp"
#include "mavlink_link/codec.hpp"
#include "sim/autopilot_filter_health.hpp"
#include "sim/sensor_errors.hpp"

namespace sim {

// [Hz] The rates of the telemetry streams of the autopilot (ArduPilot SRx_ stream rates). ArduPilot sends a message
// at most at 0.8 times its main loop rate (SCHED_LOOP_RATE), which is 50 Hz on Rover: the attitude and the IMU are at
// that limit, 40 Hz.
struct TelemetryRates
{
  double heartbeat{ 1.0 };
  double attitude{ 40.0 };
  double imu{ 40.0 };
  double position{ 25.0 };
  double wheel_distance{ 10.0 };
  double servo_output{ 10.0 };
  double filter_status{ 5.0 };
  double gnss_status{ 5.0 };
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
  AutopilotFilterHealth::Report health{};
};

// The autopilot side of the telemetry: encodes each stream as MAVLink v2 frames when it is due.
class AutopilotTelemetry
{
public:
  // `clock` stamps the messages.
  AutopilotTelemetry(TelemetryRates rates, Eigen::Isometry3d imu_mount, const control::ClockModel& clock = {});

  // True when a message is due at `time` [s].
  [[nodiscard]] auto any_due(double time) const -> bool;
  // Appends to `out` the messages that are due at `time` [s], each from `sample` and stamped with its time.
  void publish(double time, const AutopilotSample& sample, mavlink_link::Bytes& out);
  // Appends to `out` the answer to a time request that arrived at `time` [s].
  void answer(const mavlink_link::TimeSyncSample& request, double time, mavlink_link::Bytes& out);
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
  SourceClock clock_;
  Stream heartbeat_;
  Stream attitude_;
  Stream imu_;
  Stream position_;
  Stream wheel_distance_;
  Stream servo_output_;
  Stream filter_status_;
  Stream gnss_status_;
};

}// namespace sim
