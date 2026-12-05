#pragma once

#include <array>

#include "control/chassis.hpp"
#include "control/drivetrain.hpp"

namespace control {

// The layout of a vehicle on two axles, as the controller and the planner know it: its frames, its mass, its
// drivetrain and its brake balance.
struct AxleGripLayout
{
  Chassis chassis{};
  Axles axles{};
  double mass{ 1500.0 };// [kg]
  Drivetrain drivetrain{};
  double front_brake_share{ 0.6 };// fraction of the brake force on the front axle

  auto operator==(const AxleGripLayout& other) const -> bool;
};

// How the tire force of one axle comes from the motion of the vehicle, per unit mass of the vehicle:
// - along the body: longitudinal × the tire force of the whole vehicle (drive positive, braking negative),
// - across the body: lateral × a_y + yaw × ṙ. a_y is the lateral acceleration of the rear axle and ṙ the yaw
//   acceleration. The center of mass, b ahead of the rear axle, has the lateral acceleration a_y + b·ṙ.
// - its grip: the grip of the whole vehicle × (load + load_transfer × the tire force of the whole vehicle).
// With a and b the distances from the center of mass to the front and the rear axle, L the wheelbase, h the height of the
// center of mass and k² the yaw inertia per unit mass about it:
// - front: lateral b/L, yaw (b² + k²)/L, load b/L, load_transfer −h/(g·L),
// - rear: lateral a/L, yaw (a·b − k²)/L, load a/L, load_transfer h/(g·L).
struct AxleShare
{
  double longitudinal{};
  double lateral{};
  double yaw{};
  double load{};
  double load_transfer{};
};

struct AxleShares
{
  AxleShare front;
  AxleShare rear;

  [[nodiscard]] auto both() const -> std::array<AxleShare, 2> { return { front, rear }; }
};

// The shares of each axle while the vehicle passes the tire force `longitudinal_force` along the body. The brake
// balance splits braking. The drivetrain splits drive by the grip of each axle: `grip` (the grip of the whole vehicle)
// times the axle load.
auto axle_shares(const AxleGripLayout& vehicle, double longitudinal_force, double grip) -> AxleShares;

}// namespace control
