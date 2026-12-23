#pragma once

#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include "control/sensor_spec.hpp"
#include "recorded_drive.hpp"
#include "sim/gnss_receiver.hpp"
#include "sim/imu_unit.hpp"
#include "sim/scalar_sensor.hpp"

namespace recorded {

// The readings that arrived in one physics step.
struct Arrivals
{
  double now{};// [s]
  std::optional<control::Reading> heading;// the newest of the compass
  std::optional<control::Reading> wheel_speed;// the newest; empty when the sensor cannot read so low a speed
  std::vector<sim::StreamSample<control::GnssReading>> fixes;
  std::vector<sim::StreamSample<control::RawImuReading>> imu;
};

// The sensors of a set on a recorded drive.
class Sensors
{
public:
  Sensors(const Drive& drive, const control::SensorSet& set, std::uint32_t seed)
    : set_{ set }, imu_{ set.imu, drive.imu_mount, seed }, gnss_{ set.gnss, drive.antenna, seed + 1000 },
      compass_{ set.compass.timing, set.compass.heading, seed + 2000 },
      wheels_{ set.wheel_speed.timing, set.wheel_speed.speed, seed + 3000 }
  {}

  void add_fault(const sim::GnssFault& fault) { gnss_.add_fault(fault); }

  // The next moment of the drive.
  auto update(const Moment& moment) -> Arrivals
  {
    const double now = moment.motion.time;
    imu_.update(moment.motion);
    gnss_.update(moment.motion);
    compass_.update(sim::compass_heading(moment.state.yaw, set_.compass.drive_coupling, moment.drive_fraction), now);
    wheels_.update(sim::motor_wheel_speed(set_.wheel_speed, moment.wheel_speed), now);
    auto wheel_speed = wheels_.latest(now);
    if (wheel_speed and std::abs(wheel_speed->value) < set_.wheel_speed.min_speed) { wheel_speed.reset(); }
    return { .now = now,
      .heading = compass_.latest(now),
      .wheel_speed = wheel_speed,
      .fixes = gnss_.arrivals(now),
      .imu = imu_.arrivals(now) };
  }

private:
  control::SensorSet set_;
  sim::ImuUnit imu_;
  sim::GnssReceiver gnss_;
  sim::ScalarSensor compass_;
  sim::ScalarSensor wheels_;
};

}// namespace recorded
