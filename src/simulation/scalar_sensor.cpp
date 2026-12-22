#include "sim/scalar_sensor.hpp"

#include <cmath>

#include "control/angles.hpp"

namespace sim {

ScalarSensor::ScalarSensor(const control::StreamTiming& timing, const control::ErrorModel& errors, std::uint32_t seed)
  : timing_{ timing }, errors_{ errors }, seed_{ seed }, process_{ errors, seed + 1 }, stream_{ timing, seed }
{}

void ScalarSensor::update(double truth, double time)
{
  if (not stream_.due(time)) { return; }
  const double dt = last_sample_time_ ? time - *last_sample_time_ : 0.0;
  last_sample_time_ = time;
  stream_.push(process_.read(truth, dt), time);
}

auto ScalarSensor::latest(double time) -> std::optional<control::Reading>
{
  for (const auto& sample : stream_.arrived(time)) {
    const double measured_at = sample.arrives_at - timing_.latency;
    if (latest_ and measured_at < latest_->measured_at) { continue; }
    latest_ = control::Reading{ .value = sample.value,
      .standard_deviation = control::steady_deviation(errors_),
      .measured_at = measured_at };
  }
  return latest_;
}

void ScalarSensor::reset()
{
  process_ = ErrorProcess{ errors_, seed_ + 1 };
  stream_ = SampleStream<double>{ timing_, seed_ };
  last_sample_time_.reset();
  latest_.reset();
}

auto motor_wheel_speed(const control::WheelSpeedSpec& spec, double speed) -> double
{
  if (std::abs(speed) < spec.min_speed) { return 0.0; }
  return speed / (1.0 + spec.tire_growth * speed * speed);
}

auto compass_heading(double yaw, double drive_coupling, double drive_fraction) -> double
{
  return control::wrap_angle(yaw + drive_coupling * drive_fraction);
}

}// namespace sim
