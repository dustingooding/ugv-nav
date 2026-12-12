#pragma once

#include <cmath>

#include "control/guidance_runner.hpp"
#include "control/mpc_controller.hpp"
#include "control/speed_profile.hpp"
#include "control/track_speed_drive.hpp"
#include "sim/ackermann_plant.hpp"
#include "sim/skid_steer_plant.hpp"

namespace sim {

using control::AckermannModel;
using control::AxleGripLayout;
using control::GuidanceParams;
using control::MpcConfig;
using control::SkidSteerModel;
using control::SpeedProfileParams;
using control::standard_gravity;
using control::TrackGripLayout;
using control::TrackSpeedDriveParams;

// The grip that the controllers assume on ground that they did not feel yet, and the rates at which they increase it
// while the ground holds.
inline constexpr double cautious_initial_grip = 1.5;// [m/s²]
inline constexpr double grip_probe_rate = 1.0;// [m/s² per s]
inline constexpr double grip_caution_rate = 0.5;// [m/s² per s]
// Settings for the slip reading from the wheel-speed sensors (see GripEstimatorParams::tire_stiffness).
inline constexpr double slip_ratio_tolerance = 0.0005;// from the tire rolling radius
// [m/s] Tolerance of ground and wheel speed. The simulated sensors are exact unless the configuration adds noise. A
// real vehicle states the accuracy of its own sensors. With GNSS-grade ground speed (a few cm/s), the slip is readable
// only well above walking pace.
inline constexpr double speed_sensing_tolerance = 0.0;
inline constexpr double slip_min_drive = 0.2;// [m/s²]
// [rad/s] A skid-steer turns with opposite track forces that scrub the ground. Past this yaw rate the mean slip of its
// tracks does not show its net drive.
inline constexpr double skid_steer_slip_max_yaw_rate = 0.1;
// [m/s] A track slips as a fraction of its own speed, so its slip ratio below this speed is mostly sensor error.
inline constexpr double track_slip_min_speed = 0.1;
// [m/s³] The rate at which the Ackermann MPC, with its jerk weight, changes from drive up a climb to braking. The
// headless sweep shows about 2.9. The plan uses a lower value.
inline constexpr double ackermann_drive_swing_rate = 2.5;

// [m] Radius of the rejoining turns of the Ackermann vehicle: 80% of full lock, which leaves the controller room to
// correct.
inline auto ackermann_rejoin_turning_radius() -> double
{
  const AckermannModel model{};
  return model.wheelbase / std::tan(0.8 * model.max_steering_angle);
}
// [m] Radius of the rejoining turns of the skid-steer: a walking-pace turn. The skid-steer can also pivot.
inline constexpr double skid_steer_rejoin_turning_radius = 2.0;

// Tuned start values for each vehicle type. Turn weights are different because the turn input is different: steering
// angle [rad] for Ackermann, yaw rate [rad/s] for skid-steer.
struct AckermannDefaults
{
  static auto model() -> AckermannModel { return AckermannModel{}; }
  static auto plant() -> AckermannPlantParams { return AckermannPlantParams{}; }
  // Tuned for a comfortable ride (a human aboard): gentle cornering and limited net acceleration and deceleration keep
  // the speed steady as the curvature changes along a course.
  static auto speed_profile() -> SpeedProfileParams
  {
    return SpeedProfileParams{ .cruise_speed = 8.0,
      .max_lateral_acceleration = 1.6,
      .max_acceleration = 1.1,
      .max_deceleration = 1.4,
      .drive_swing_rate = ackermann_drive_swing_rate,
      .turning_radius = ackermann_rejoin_turning_radius(),
      .ground = {} };
  }
  // Sized for a car: a 1 m deadband about the path and a 4 m recovery distance.
  static auto guidance() -> GuidanceParams { return GuidanceParams{}; }
  static auto mpc() -> MpcConfig
  {
    MpcConfig config;
    config.longitudinal = plant().longitudinal;
    // Damp input oscillation for a smoother ride:
    // - The turn-rate weight is the main control on steering weave.
    // - The jerk (acceleration-rate) weight softens the longitudinal push and pull.
    // - The speed weight increases with it, so the vehicle reaches a commanded speed quickly
    //   (tests/test_closed_loop.cpp).
    config.weights.turn_rate = 6.0;
    config.weights.acceleration_rate = 1.0;
    config.weights.speed = 6.0;
    config.grip.nominal = plant().body.traction_coefficient * standard_gravity;
    config.grip.initial = cautious_initial_grip;
    config.grip.probe_rate = grip_probe_rate;
    config.grip.caution_rate = grip_caution_rate;
    config.grip.tire_stiffness = plant().tires.longitudinal_stiffness;
    config.slip_ratio_tolerance = slip_ratio_tolerance;
    config.speed_sensing_tolerance = speed_sensing_tolerance;
    config.grip.slip_min_drive = slip_min_drive;
    config.axle_grip = AxleGripLayout{ .chassis = plant().chassis,
      .axles = plant().axles,
      .mass = plant().body.mass,
      .drivetrain = plant().drivetrain,
      .front_brake_share = plant().front_brake_share };
    return config;
  }
};

struct SkidSteerDefaults
{
  static auto model() -> SkidSteerModel { return SkidSteerModel{}; }
  static auto plant() -> SkidSteerPlantParams { return SkidSteerPlantParams{}; }
  static auto drive() -> TrackSpeedDriveParams { return TrackSpeedDriveParams{}; }
  static auto speed_profile() -> SpeedProfileParams
  {
    return SpeedProfileParams{
      .cruise_speed = 3.5, .max_lateral_acceleration = 1.5, .max_acceleration = 1.0, .max_deceleration = 1.5,
      .turning_radius = skid_steer_rejoin_turning_radius, .ground = {}
    };
  }
  static auto guidance() -> GuidanceParams { return GuidanceParams{}; }
  static auto mpc() -> MpcConfig
  {
    MpcConfig config;
    config.longitudinal = plant().longitudinal;
    config.weights.turn = 0.5;
    config.weights.turn_rate = 0.5;
    config.grip.nominal = plant().body.traction_coefficient * standard_gravity;
    config.grip.initial = cautious_initial_grip;
    config.grip.probe_rate = grip_probe_rate;
    config.grip.caution_rate = grip_caution_rate;
    config.grip.tire_stiffness = plant().traction.longitudinal_stiffness;
    config.slip_max_yaw_rate = skid_steer_slip_max_yaw_rate;
    config.slip_reference_floor = 0.0;
    config.slip_min_speed = track_slip_min_speed;
    config.slip_ratio_tolerance = slip_ratio_tolerance;
    config.speed_sensing_tolerance = speed_sensing_tolerance;
    config.grip.slip_min_drive = slip_min_drive;
    config.speed_driven = true;
    config.turn_response = { .time_constant = 1.0, .min_yaw_rate = 0.05, .least_response = 0.1 };
    config.track_grip = TrackGripLayout{ .chassis = plant().chassis,
      .tracks = plant().tracks,
      .mass = plant().body.mass,
      .cornering_stiffness = plant().traction.cornering_stiffness };
    return config;
  }
};

}// namespace sim
