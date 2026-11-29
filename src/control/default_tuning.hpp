#pragma once

#include "control/ackermann_plant.hpp"
#include "control/mpc_controller.hpp"
#include "control/skid_steer_plant.hpp"
#include "control/speed_profile.hpp"

namespace control {

// Grip the controllers assume on ground they have not yet felt, and how fast they push for more as it holds.
inline constexpr double cautious_initial_grip = 1.5;// [m/s²]
inline constexpr double grip_probe_rate = 1.0;// [m/s² per s]
inline constexpr double grip_caution_rate = 0.5;// [m/s² per s]

// Tuned starting points per vehicle type. Turn weights differ because the turn input differs:
// steering angle [rad] for Ackermann, yaw rate [rad/s] for skid-steer.
struct AckermannDefaults
{
  static auto model() -> AckermannModel { return AckermannModel{}; }
  static auto plant() -> AckermannPlantParams { return AckermannPlantParams{}; }
  // Tuned for a comfortable ride (a human aboard): gentle cornering and limited
  // net accel/decel keep the speed from surging as curvature varies along a course.
  static auto speed_profile() -> SpeedProfileParams
  {
    return SpeedProfileParams{ .cruise_speed = 8.0,
      .max_lateral_acceleration = 1.6,
      .max_acceleration = 1.1,
      .max_deceleration = 1.4,
      .ground = {} };
  }
  static auto mpc() -> MpcConfig
  {
    MpcConfig config;
    config.longitudinal = plant().longitudinal;
    // Damp input oscillation for a smoother ride. The turn-rate weight is the
    // main lever against steering weave; the jerk (acceleration-rate) weight
    // softens the longitudinal push-and-pull. The speed weight is raised with it
    // so the vehicle still reaches a commanded speed promptly rather than
    // drifting in on a slow tail (tests/test_closed_loop.cpp).
    config.weights.turn_rate = 6.0;
    config.weights.acceleration_rate = 1.0;
    config.weights.speed = 6.0;
    config.grip.nominal = plant().body.traction_coefficient * standard_gravity;
    config.grip.initial = cautious_initial_grip;
    config.grip.probe_rate = grip_probe_rate;
    config.grip.caution_rate = grip_caution_rate;
    return config;
  }
};

struct SkidSteerDefaults
{
  static auto model() -> SkidSteerModel { return SkidSteerModel{}; }
  static auto plant() -> SkidSteerPlantParams { return SkidSteerPlantParams{}; }
  static auto speed_profile() -> SpeedProfileParams
  {
    return SpeedProfileParams{
      .cruise_speed = 3.5, .max_lateral_acceleration = 1.5, .max_acceleration = 1.0, .max_deceleration = 1.5, .ground = {}
    };
  }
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
    return config;
  }
};

}// namespace control
