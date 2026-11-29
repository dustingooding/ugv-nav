#include "control/slip.hpp"

#include <algorithm>
#include <cmath>

namespace control {

auto lateral_gravity(const Terrain& terrain, const VehicleState& pose) -> double
{
  const auto gravity = in_plane_gravity(terrain, pose.x, pose.y);
  return -gravity.east * std::sin(pose.yaw) + gravity.north * std::cos(pose.yaw);
}

auto update_lateral_slip(double lateral_velocity,
  const VehicleState& pose,
  double longitudinal_speed,
  double yaw_rate,
  double tractive_accel,
  const Terrain& terrain,
  const VehicleBody& body,
  double dt) -> LateralSlip
{
  const double left_east = -std::sin(pose.yaw);
  const double left_north = std::cos(pose.yaw);

  const auto slope = terrain.gradient(pose.x, pose.y);
  const double cos_pitch = 1.0 / std::sqrt(1.0 + slope.east * slope.east + slope.north * slope.north);
  const double budget = body.traction_coefficient * standard_gravity * cos_pitch;
  const double lateral_budget = std::sqrt(std::max(0.0, budget * budget - tractive_accel * tractive_accel));

  const double gravity_lateral = lateral_gravity(terrain, pose);
  const double centripetal = yaw_rate * longitudinal_speed;

  // Tyre force wanted to curve the velocity with the heading, cancel the
  // cross-slope pull, and arrest existing slip.
  const double wanted = centripetal - gravity_lateral - lateral_velocity / dt;
  const double tyre = std::clamp(wanted, -lateral_budget, lateral_budget);
  const double actual = tyre + gravity_lateral;// lateral acceleration the ground actually delivers
  const double velocity = lateral_velocity + (actual - centripetal) * dt;

  return { .velocity = velocity,
    .displacement_east = velocity * left_east * dt,
    .displacement_north = velocity * left_north * dt,
    .acceleration = actual };
}

}// namespace control
