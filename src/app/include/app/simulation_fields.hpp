#pragma once

#include "config/control_fields.hpp"
#include "sim/ackermann_plant.hpp"
#include "sim/autopilot_plant.hpp"
#include "sim/closed_loop_simulation.hpp"
#include "sim/skid_steer_plant.hpp"
#include "sim/tire.hpp"

// The fields of the simulation-side parameter structures, in SI units.
namespace config {

template<typename Visitor> void describe(Visitor& visitor, sim::SteeringLimits& steering)
{
  visitor.field("max_steering_angle", steering.max_steering_angle);
  visitor.field("max_steering_rate", steering.max_steering_rate);
}

template<typename Visitor> void describe(Visitor& visitor, sim::TractionCurve& traction)
{
  visitor.field("longitudinal_stiffness", traction.longitudinal_stiffness);
  visitor.field("cornering_stiffness", traction.cornering_stiffness);
  visitor.field("sliding_fraction", traction.sliding_fraction);
  visitor.field("wheel_inertia_ratio", traction.wheel_inertia_ratio);
}

template<typename Visitor> void describe(Visitor& visitor, sim::AckermannPlantParams& plant)
{
  visitor.field("steering", plant.steering);
  visitor.field("axles", plant.axles);
  visitor.field("chassis", plant.chassis);
  visitor.field("steering_time_constant", plant.steering_time_constant);
  visitor.field("acceleration_time_constant", plant.acceleration_time_constant);
  visitor.field("longitudinal", plant.longitudinal);
  visitor.field("body", plant.body);
  visitor.field("tires", plant.tires);
  visitor.field("drivetrain", plant.drivetrain);
  visitor.field("front_brake_share", plant.front_brake_share);
}

template<typename Visitor> void describe(Visitor& visitor, sim::TrackDriveLimits& limits)
{
  visitor.field("max_track_speed", limits.max_track_speed);
  visitor.field("max_yaw_rate", limits.max_yaw_rate);
}

template<typename Visitor> void describe(Visitor& visitor, sim::SkidSteerPlantParams& plant)
{
  visitor.field("limits", plant.limits);
  visitor.field("track_width_multiplier", plant.track_width_multiplier);
  visitor.field("track_time_constant", plant.track_time_constant);
  visitor.field("max_track_acceleration", plant.max_track_acceleration);
  visitor.field("max_track_force", plant.max_track_force);
  visitor.field("longitudinal", plant.longitudinal);
  visitor.field("body", plant.body);
  visitor.field("traction", plant.traction);
  visitor.field("chassis", plant.chassis);
  visitor.field("tracks", plant.tracks);
}

template<typename Visitor> void describe(Visitor& visitor, sim::AutopilotLoopGains& gains)
{
  visitor.field("p", gains.p);
  visitor.field("i", gains.i);
  visitor.field("ff", gains.ff);
  visitor.field("imax", gains.imax);
  visitor.field("error_filter", gains.error_filter);
}

template<typename Visitor> void describe(Visitor& visitor, sim::AutopilotParams& autopilot)
{
  visitor.field("loop_period", autopilot.loop_period);
  visitor.field("speed", autopilot.speed);
  visitor.field("acceleration_max", autopilot.acceleration_max);
  visitor.field("deceleration_max", autopilot.deceleration_max);
  visitor.field("cruise_speed", autopilot.cruise_speed);
  visitor.field("cruise_throttle", autopilot.cruise_throttle);
  visitor.field("steering", autopilot.steering);
  visitor.field("turn_rate_max", autopilot.turn_rate_max);
  visitor.field("turn_acceleration_max", autopilot.turn_acceleration_max);
  visitor.field("turn_max_g", autopilot.turn_max_g);
  visitor.field("guided_timeout", autopilot.guided_timeout);
}

template<typename Visitor> void describe(Visitor& visitor, sim::MeasurementNoise& noise)
{
  visitor.field("position", noise.position);
  visitor.field("yaw", noise.yaw);
  visitor.field("speed", noise.speed);
  visitor.field("acceleration", noise.acceleration);
  visitor.field("yaw_rate", noise.yaw_rate);
  visitor.field("wheel_speed", noise.wheel_speed);
  visitor.field("drive", noise.drive);
}

// The speed profile, the guidance and the IMU mount come from the active vehicle, not from this section.
template<typename Visitor> void describe(Visitor& visitor, sim::SimulationConfig& simulation)
{
  visitor.field("max_physics_dt", simulation.max_physics_dt);
  visitor.field("control_period", simulation.control_period);
  visitor.field("sensing_delay", simulation.sensing_delay);
  visitor.field("actuation_delay", simulation.actuation_delay);
  visitor.field("noise", simulation.noise);
  visitor.field("drive_sensor_tolerance", simulation.drive_sensor_tolerance);
  visitor.field("seed", simulation.seed);
  visitor.field("yaw_acceleration_time_constant", simulation.yaw_acceleration_time_constant);
}

}// namespace config
