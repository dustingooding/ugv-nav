#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

#include "control/control_cycle_input.hpp"
#include "control/ground_estimator.hpp"

// A truck of the size of the X-Maxx on two axles whose tires need a slip angle for a side force: a brush tire for each
// axle, with the load that the drive moves between the axles. The body is stiff, and the sensors are exact.
struct CorneringTruck
{
  double cornering_stiffness{ 8.0 };// force per unit normal load, per radian of slip angle
  double friction{ 0.9 };
  double front_stiffness_share{ 1.0 };// the cornering stiffness of the front tires, as a fraction of the rear one
  double lateral_gravity{};// [m/s²] the pull of a side slope, positive to the left

  static constexpr double wheelbase{ 0.48 };
  static constexpr double to_rear{ 0.24 };// [m] from the center of mass to the rear axle, and to the front axle
  static constexpr double height{ 0.19 };// [m] of the center of mass
  static constexpr double radius_squared{ 0.075 };// [m²] yaw inertia per unit mass
};

struct Maneuver
{
  double speed{};// [m/s] at the start
  double drive{};// [m/s²]
  std::function<double(double)> steering;// [rad] at a time [s], zero before the start
  double duration{};// [s]
};

struct DriveRecord
{
  double slide_began{ std::numeric_limits<double>::infinity() };// [s] an axle came to the peak of its tires
  double slide_found{ std::numeric_limits<double>::infinity() };// [s] the estimator says that the tires slide
  double most_lateral{};// [m/s²]
  double least_grip{ std::numeric_limits<double>::infinity() };// that the estimator learned
};

// The side force of a brush tire per unit of its load, positive to the left, at a slip angle `angle` to the right.
inline auto brush_force(double angle, double stiffness, double grip) -> double
{
  const double slip = std::min(1.0, std::abs(angle) * stiffness / (3.0 * grip));
  return std::copysign(grip * (1.0 - std::pow(1.0 - slip, 3.0)), angle);
}

inline auto drive(control::GroundEstimator<control::AckermannModel>& estimator,
  const CorneringTruck& truck,
  const Maneuver& maneuver) -> DriveRecord
{
  constexpr double dt = 0.0005;
  constexpr int steps_per_cycle = 40;
  // Before the start, the truck rolls straight at a constant speed until its tires hold it on the side slope.
  constexpr int settling_steps = 4000;
  DriveRecord record;
  double speed = maneuver.speed;
  double side_speed = 0.0;// [m/s] of the rear axle, positive to the left
  double yaw_rate = 0.0;
  const double normal_gravity = std::sqrt(
    control::standard_gravity * control::standard_gravity - truck.lateral_gravity * truck.lateral_gravity);
  const double front_stiffness = truck.front_stiffness_share * truck.cornering_stiffness;
  const double front_peak = 3.0 * truck.friction / front_stiffness;
  const double rear_peak = 3.0 * truck.friction / truck.cornering_stiffness;
  for (int step = -settling_steps; step * dt <= maneuver.duration; ++step) {
    const double time = step * dt;
    const bool started = step > 0;
    const double steering = started ? maneuver.steering(time) : 0.0;
    const double pull = started ? maneuver.drive : 0.0;
    const double transfer = CorneringTruck::height / CorneringTruck::wheelbase * pull;
    const double front_load = 0.5 * normal_gravity - transfer;
    const double rear_load = 0.5 * normal_gravity + transfer;
    const double front_angle = steering - std::atan((side_speed + CorneringTruck::wheelbase * yaw_rate) / speed);
    const double rear_angle = -std::atan(side_speed / speed);
    const double front = front_load * brush_force(front_angle, front_stiffness, truck.friction) * std::cos(steering);
    const double rear = rear_load * brush_force(rear_angle, truck.cornering_stiffness, truck.friction);
    const double yaw_acceleration = CorneringTruck::to_rear * (front - rear) / CorneringTruck::radius_squared;
    const double at_center = front + rear + truck.lateral_gravity;
    const double at_rear_axle = at_center - CorneringTruck::to_rear * yaw_acceleration;
    side_speed += (at_rear_axle - speed * yaw_rate) * dt;
    yaw_rate += yaw_acceleration * dt;
    speed += pull * dt;
    if (not started) { continue; }
    if (std::abs(front_angle) >= front_peak or std::abs(rear_angle) >= rear_peak) {
      record.slide_began = std::min(record.slide_began, time);
    }
    if (step % steps_per_cycle != 0) { continue; }
    control::ControlCycleInput input{ .time = time,
      .elapsed = steps_per_cycle * dt,
      .estimate = control::exact_estimate({ .speed = speed }, time) };
    input.turn = control::Reading{ .value = steering };
    input.imu = control::ImuReading{ .longitudinal_acceleration = maneuver.drive,
      .lateral_acceleration = at_rear_axle,
      .yaw_rate = yaw_rate,
      .yaw_acceleration = yaw_acceleration,
      .lateral_gravity = truck.lateral_gravity,
      .normal_gravity = normal_gravity };
    estimator.update(input, { .acceleration = maneuver.drive, .turn = steering });
    const auto learned = estimator.estimate();
    if (learned.sliding) { record.slide_found = std::min(record.slide_found, time); }
    record.least_grip = std::min(record.least_grip, learned.grip.value_or(std::numeric_limits<double>::infinity()));
    record.most_lateral = std::max(record.most_lateral, std::abs(at_rear_axle - truck.lateral_gravity));
  }
  return record;
}
