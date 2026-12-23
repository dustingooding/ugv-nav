#pragma once

#include <cmath>

namespace control {

// The error of one scalar channel of a sensor: a sum of parts. Each value is a standard deviation. Zero leaves the part
// out.
struct ErrorModel
{
  double white{};// of the noise of each sample
  double bias{};// of the turn-on bias, drawn once per run
  double random_walk{};// [unit/√s] of the change of the bias
  double markov_deviation{};// of a first-order Gauss-Markov error at its steady state
  double markov_time{};// [s] the correlation time of the Gauss-Markov error
  double scale{};// of the scale factor error, drawn once per run
  double resolution{};// the step to which a reading is rounded; zero: no rounding

  auto operator==(const ErrorModel&) const -> bool = default;
};

// The standard deviation of the error of a reading from the white noise, the bias and the Gauss-Markov error. It leaves
// out the random walk, which grows over a run, the scale factor, which grows with the value, and the resolution.
[[nodiscard]] inline auto steady_deviation(const ErrorModel& error) -> double
{
  return std::sqrt(error.white * error.white + error.bias * error.bias + error.markov_deviation * error.markov_deviation);
}

// The clock that stamps the samples of a sensor or a device.
struct ClockModel
{
  double offset{};// [s] of the source clock from the true time at the start
  double rate_error_ppm{};// the source clock runs fast by this many parts per million
  double resolution{};// [s] the step of its stamps; zero: no rounding

  auto operator==(const ClockModel&) const -> bool = default;
};

// When a sensor samples and when its samples arrive. A rate of zero: the vehicle has no such sensor.
struct StreamTiming
{
  double rate{};// [Hz]
  double phase{};// [s] the time of the first sample
  double latency{};// [s] the least time from the sample to its arrival
  double jitter{};// [s] the standard deviation of a half-normal delay added to the latency
  double dropout{};// the fraction of samples that never arrive

  auto operator==(const StreamTiming&) const -> bool = default;
};

// An IMU at the imu frame of the chassis. The accelerometer reads the specific force, gravity included.
struct ImuSpec
{
  StreamTiming timing;
  ClockModel clock;
  ErrorModel acceleration;// [m/s²] of each axis
  ErrorModel angular_rate;// [rad/s] of each axis

  auto operator==(const ImuSpec&) const -> bool = default;
};

enum class GnssFix { code_only, rtk_float, rtk_fixed };

// The errors of a GNSS receiver with one kind of fix.
struct GnssFixErrors
{
  ErrorModel position;// [m] of each horizontal axis
  ErrorModel velocity;// [m/s] of each horizontal axis

  auto operator==(const GnssFixErrors&) const -> bool = default;
};

// A GNSS receiver with its antenna at the gnss_antenna frame of the chassis.
struct GnssSpec
{
  StreamTiming timing;
  ClockModel clock;
  GnssFix fix{ GnssFix::rtk_fixed };// the kind of fix at the start
  GnssFixErrors rtk_fixed;
  GnssFixErrors rtk_float;
  GnssFixErrors code_only;

  auto operator==(const GnssSpec&) const -> bool = default;
};

// A magnetometer that gives the heading.
struct CompassSpec
{
  StreamTiming timing;
  ErrorModel heading;// [rad]
  double drive_coupling{};// [rad] the heading error from the motor current at full drive

  auto operator==(const CompassSpec&) const -> bool = default;
};

// The wheel speed from the motor speed (ESC ERPM) or from wheel encoders. The motor turns the wheels through the
// differentials, so its speed is the average of the driven wheels.
struct WheelSpeedSpec
{
  StreamTiming timing;
  ErrorModel speed;// [m/s]
  // [m/s] Below this speed a sensorless motor controller cannot read the motor speed and reads zero.
  double min_speed{};
  // [per (m/s)²] The rolling radius grows by this times the speed squared, as a soft tire grows at speed. The reading
  // uses the radius at rest, so it reads low.
  double tire_growth{};

  auto operator==(const WheelSpeedSpec&) const -> bool = default;
};

// The deviation of the scale error of a wheel speed of `speed` [m/s]: the rolling radius at rest, and its growth.
inline auto scale_deviation(const WheelSpeedSpec& spec, double speed) -> double
{
  return std::hypot(spec.speed.scale, spec.tire_growth * speed * speed);
}

// A sensor of the steering angle of an Ackermann vehicle.
struct SteeringSpec
{
  StreamTiming timing;
  ErrorModel angle;// [rad]

  auto operator==(const SteeringSpec&) const -> bool = default;
};

// The sensors of a vehicle. With ground_truth, the truth provider gives the estimate and the other members are not
// used.
struct SensorSet
{
  bool ground_truth{ true };
  ImuSpec imu;
  GnssSpec gnss;
  CompassSpec compass;
  WheelSpeedSpec wheel_speed;
  SteeringSpec steering;

  auto operator==(const SensorSet&) const -> bool = default;
};

}// namespace control
