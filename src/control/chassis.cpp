#include "control/chassis.hpp"

#include <algorithm>

namespace control {

auto yaw_inertia(const Chassis& chassis) -> double
{
  const Eigen::Matrix3d rotation = chassis.center_of_mass.linear();
  const Eigen::Matrix3d in_base_link = rotation * chassis.inertia * rotation.transpose();
  return in_base_link(2, 2);
}

auto wheelbase(const Axles& axles) -> double { return axles.front.translation().x() - axles.rear.translation().x(); }

// Pitch balance about the center of mass: the normal loads and the tire forces at the ground (a height h below the
// center of mass) have no net moment. Thus N_front · L = N · (x_cm − x_rear) − h · F_x.
auto axle_loads(const Chassis& chassis, const Axles& axles, double normal_gravity, double longitudinal_force) -> AxlePair
{
  const Eigen::Vector3d center = chassis.center_of_mass.translation();
  const Eigen::Vector3d front = axles.front.translation();
  const Eigen::Vector3d rear = axles.rear.translation();
  const double ground_height = 0.5 * (front.z() + rear.z());
  const double height = center.z() - ground_height;
  const double front_load =
    (normal_gravity * (center.x() - rear.x()) - height * longitudinal_force) / wheelbase(axles);
  const double clamped = std::clamp(front_load, 0.0, normal_gravity);
  return { .front = clamped, .rear = normal_gravity - clamped };
}

}// namespace control
