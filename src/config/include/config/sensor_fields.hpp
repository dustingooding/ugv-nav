#pragma once

#include <array>
#include <string_view>
#include <utility>

#include "config/fields.hpp"
#include "control/sensor_spec.hpp"

// The fields of the sensor descriptions, in SI units.
namespace config {

template<> struct EnumNames<control::GnssFix>
{
  static constexpr std::array names{ std::pair{ control::GnssFix::code_only, std::string_view{ "code_only" } },
    std::pair{ control::GnssFix::rtk_float, std::string_view{ "rtk_float" } },
    std::pair{ control::GnssFix::rtk_fixed, std::string_view{ "rtk_fixed" } } };
};

template<typename Visitor> void describe(Visitor& visitor, control::ErrorModel& error)
{
  visitor.field("white", error.white);
  visitor.field("bias", error.bias);
  visitor.field("random_walk", error.random_walk);
  visitor.field("markov_deviation", error.markov_deviation);
  visitor.field("markov_time", error.markov_time);
  visitor.field("scale", error.scale);
  visitor.field("resolution", error.resolution);
}

template<typename Visitor> void describe(Visitor& visitor, control::ClockModel& clock)
{
  visitor.field("offset", clock.offset);
  visitor.field("rate_error_ppm", clock.rate_error_ppm);
  visitor.field("resolution", clock.resolution);
}

template<typename Visitor> void describe(Visitor& visitor, control::StreamTiming& timing)
{
  visitor.field("rate", timing.rate);
  visitor.field("phase", timing.phase);
  visitor.field("latency", timing.latency);
  visitor.field("jitter", timing.jitter);
  visitor.field("dropout", timing.dropout);
}

template<typename Visitor> void describe(Visitor& visitor, control::ImuSpec& imu)
{
  visitor.field("timing", imu.timing);
  visitor.field("clock", imu.clock);
  visitor.field("acceleration", imu.acceleration);
  visitor.field("angular_rate", imu.angular_rate);
}

template<typename Visitor> void describe(Visitor& visitor, control::GnssFixErrors& errors)
{
  visitor.field("position", errors.position);
  visitor.field("velocity", errors.velocity);
}

template<typename Visitor> void describe(Visitor& visitor, control::GnssSpec& gnss)
{
  visitor.field("timing", gnss.timing);
  visitor.field("clock", gnss.clock);
  visitor.field("fix", gnss.fix);
  visitor.field("rtk_fixed", gnss.rtk_fixed);
  visitor.field("rtk_float", gnss.rtk_float);
  visitor.field("code_only", gnss.code_only);
}

template<typename Visitor> void describe(Visitor& visitor, control::CompassSpec& compass)
{
  visitor.field("timing", compass.timing);
  visitor.field("heading", compass.heading);
  visitor.field("drive_coupling", compass.drive_coupling);
}

template<typename Visitor> void describe(Visitor& visitor, control::WheelSpeedSpec& wheel_speed)
{
  visitor.field("timing", wheel_speed.timing);
  visitor.field("speed", wheel_speed.speed);
  visitor.field("min_speed", wheel_speed.min_speed);
  visitor.field("tire_growth", wheel_speed.tire_growth);
}

template<typename Visitor> void describe(Visitor& visitor, control::SteeringSpec& steering)
{
  visitor.field("timing", steering.timing);
  visitor.field("angle", steering.angle);
}

template<typename Visitor> void describe(Visitor& visitor, control::SensorSet& sensors)
{
  visitor.field("ground_truth", sensors.ground_truth);
  visitor.field("imu", sensors.imu);
  visitor.field("gnss", sensors.gnss);
  visitor.field("compass", sensors.compass);
  visitor.field("wheel_speed", sensors.wheel_speed);
  visitor.field("steering", sensors.steering);
}

}// namespace config
