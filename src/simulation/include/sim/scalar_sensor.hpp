#pragma once

#include <cstdint>
#include <optional>

#include "control/sensor_spec.hpp"
#include "control/state_estimate.hpp"
#include "sim/sensor_errors.hpp"

namespace sim {

// A sensor that reads one value, with the errors of its channel, through its timing. The vehicle interface dates
// each reading at its arrival less the nominal latency, so jitter shows as an error of the date. Each reading states
// the steady deviation of its errors.
class ScalarSensor
{
public:
  ScalarSensor(const control::StreamTiming& timing, const control::ErrorModel& errors, std::uint32_t seed);

  // The true value at true time `time`, each physics step.
  void update(double truth, double time);

  // The newest reading that arrived by `time`. Empty before the first one, and with a rate of 0.
  [[nodiscard]] auto latest(double time) -> std::optional<control::Reading>;

  void reset();

private:
  control::StreamTiming timing_;
  control::ErrorModel errors_;
  std::uint32_t seed_;
  ErrorProcess process_;
  SampleStream<double> stream_;
  std::optional<double> last_sample_time_;
  std::optional<control::Reading> latest_;
};

// [m/s] What a motor-speed (ERPM) wheel speed reads for the true wheel speed `speed`: the tire's growth makes it read
// low, and below the least speed of a sensorless motor controller it reads zero.
[[nodiscard]] auto motor_wheel_speed(const control::WheelSpeedSpec& spec, double speed) -> double;

// [rad] What a compass reads for the true heading `yaw`: the field of the motor current turns it by `drive_coupling`
// at full drive, with the sign of the drive. `drive_fraction` is the drive over the full drive.
[[nodiscard]] auto compass_heading(double yaw, double drive_coupling, double drive_fraction) -> double;

}// namespace sim
