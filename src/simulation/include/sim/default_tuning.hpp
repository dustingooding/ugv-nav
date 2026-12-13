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

// [m] Radius of the rejoining turns of an Ackermann vehicle: 80% of full lock, which leaves the controller room to
// correct.
inline auto ackermann_rejoin_turning_radius(const AckermannModel& model = {}) -> double
{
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

// A Traxxas X-Maxx 8S (a 1/5-scale RC monster truck) with an autonomy payload. Published specifications (Traxxas
// 77096-4): 8.66 kg without batteries, wheelbase 0.480 m, track 0.540 m, 8.4 in tires, shaft-driven four-wheel drive,
// 42 mph on stock gearing. The batteries (two 4S packs), the payload (compute, cameras, GNSS), the center of mass, the
// steering lock, the lags, the tires and the power are estimates: start values for system identification.
struct XMaxxDefaults
{
  static auto model() -> AckermannModel
  {
    const auto truck = plant();
    return AckermannModel{ .wheelbase = control::wheelbase(truck.axles),
      .max_steering_angle = truck.steering.max_steering_angle,
      .max_steering_rate = truck.steering.max_steering_rate };
  }
  static auto plant() -> AckermannPlantParams
  {
    constexpr double truck_mass = 8.66;// [kg]
    constexpr double battery_mass = 2 * 0.73;// [kg] two 4S packs
    constexpr double payload_mass = 1.5;// [kg] compute, cameras, GNSS and mounts on the top deck
    constexpr double mass = truck_mass + battery_mass + payload_mass;
    // A box of the length, width and height of the truck.
    constexpr double length = 0.779;
    constexpr double width = 0.540;
    constexpr double height = 0.355;
    const Eigen::Vector3d box_inertia{ mass * (width * width + height * height) / 12.0,
      mass * (length * length + height * height) / 12.0,
      mass * (length * length + width * width) / 12.0 };
    return AckermannPlantParams{
      .steering = { .max_steering_angle = 0.45, .max_steering_rate = 4.0 },
      .axles = { .front = control::pose_at(0.48, 0.0, 0.0), .rear = Eigen::Isometry3d::Identity() },
      // The payload on the top deck lifts the center of mass. The IMU of the autopilot sits on the top deck.
      .chassis = { .center_of_mass = control::pose_at(0.24, 0.0, 0.19),
        .inertia = box_inertia.asDiagonal(),
        .imu = control::pose_at(0.28, 0.0, 0.30) },
      .steering_time_constant = 0.08,
      .acceleration_time_constant = 0.08,
      // Below the wheelie limit (g · 0.24 / 0.19 = 12 m/s²) and below the grip of dry ground.
      .longitudinal = { .max_acceleration = 6.0, .max_deceleration = 6.0, .max_speed = 18.0 },
      .body = { .mass = mass,
        .rolling_resistance = 0.03,
        .drag_area = 0.19,
        .traction_coefficient = 0.9,
        .max_drive_power = 2'500.0 },
      // Soft tires with tall sidewalls: they slip more for the same force than the tires of the car.
      .tires = { .longitudinal_stiffness = 8.0,
        .cornering_stiffness = 8.0,
        .sliding_fraction = 0.75,
        .wheel_inertia_ratio = 0.2 },
      .drivetrain = { .driven_axles = control::DrivenAxles::all,
        .center_differential = control::Differential::limited_slip,
        .torque_bias_ratio = 2.0 },
      // The motor brakes through the drivetrain, so the center differential splits the braking too.
      .front_brake_share = 0.5,
    };
  }
  // No one aboard: the truck corners harder than the car, but the speed profile keeps its lateral acceleration well
  // below the rollover limit of the tall truck (track / (2 · COM height) · g, about 14 m/s²), because the plant does
  // not model roll.
  static auto speed_profile() -> SpeedProfileParams
  {
    return SpeedProfileParams{ .cruise_speed = 4.0,
      .max_lateral_acceleration = 3.0,
      .max_acceleration = 2.0,
      .max_deceleration = 2.5,
      .drive_swing_rate = ackermann_drive_swing_rate,
      .turning_radius = ackermann_rejoin_turning_radius(model()),
      .ground = {} };
  }
  // Sized for the truck: a 0.3 m deadband about the path, a 0.5 m waypoint tolerance and a 1.5 m recovery distance.
  static auto guidance() -> GuidanceParams
  {
    GuidanceParams guidance;
    guidance.waypoint_tolerance = 0.5;
    guidance.cross_track_deadband = 0.3;
    guidance.recovery_distance = 1.5;
    guidance.stopped_speed = 0.1;
    guidance.impasse.stall_distance = 0.25;
    guidance.impasse.slide_growth = 0.25;
    return guidance;
  }
  static auto mpc() -> MpcConfig
  {
    const auto truck = plant();
    MpcConfig config;
    config.longitudinal = truck.longitudinal;
    config.weights.turn_rate = 6.0;
    config.weights.acceleration_rate = 1.0;
    config.weights.speed = 6.0;
    config.grip.nominal = truck.body.traction_coefficient * standard_gravity;
    config.grip.initial = cautious_initial_grip;
    config.grip.probe_rate = grip_probe_rate;
    config.grip.caution_rate = grip_caution_rate;
    config.grip.tire_stiffness = truck.tires.longitudinal_stiffness;
    config.slip_ratio_tolerance = slip_ratio_tolerance;
    config.speed_sensing_tolerance = speed_sensing_tolerance;
    config.grip.slip_min_drive = slip_min_drive;
    config.axle_grip = AxleGripLayout{ .chassis = truck.chassis,
      .axles = truck.axles,
      .mass = truck.body.mass,
      .drivetrain = truck.drivetrain,
      .front_brake_share = truck.front_brake_share };
    return config;
  }
};

}// namespace sim
