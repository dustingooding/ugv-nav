#include "control/axle_grip.hpp"

#include <algorithm>
#include <cmath>

#include "control/vehicle_body.hpp"

namespace control {

auto AxleGripLayout::operator==(const AxleGripLayout& other) const -> bool
{
  return chassis.center_of_mass.matrix() == other.chassis.center_of_mass.matrix()
         and chassis.inertia == other.chassis.inertia and chassis.imu.matrix() == other.chassis.imu.matrix()
         and axles.front.matrix() == other.axles.front.matrix() and axles.rear.matrix() == other.axles.rear.matrix()
         and mass == other.mass and drivetrain == other.drivetrain and front_brake_share == other.front_brake_share;
}

namespace {
  // The fraction of the drive that the front axle passes. A light drive shows the split before an axle reaches its grip.
  auto front_drive_share(const AxleGripLayout& vehicle, double drive, double grip) -> double
  {
    constexpr double light_drive = 1e-3;
    const double applied = std::max(drive, light_drive);
    const auto loads = axle_loads(vehicle.chassis, vehicle.axles, standard_gravity, applied);
    const double grip_per_load = std::isfinite(grip) ? grip / standard_gravity : 1.0;
    const AxleContacts contacts{ .front = { .load = loads.front, .grip = grip_per_load * loads.front },
      .rear = { .load = loads.rear, .grip = grip_per_load * loads.rear } };
    return split_drive(vehicle.drivetrain, applied, contacts).front / applied;
  }
}// namespace

auto axle_shares(const AxleGripLayout& vehicle, double longitudinal_force, double grip) -> AxleShares
{
  const Eigen::Vector3d center = vehicle.chassis.center_of_mass.translation();
  const Eigen::Vector3d front = vehicle.axles.front.translation();
  const Eigen::Vector3d rear = vehicle.axles.rear.translation();
  const double length = wheelbase(vehicle.axles);
  const double to_front = front.x() - center.x();
  const double to_rear = center.x() - rear.x();
  const double height = center.z() - 0.5 * (front.z() + rear.z());
  const double radius_squared = yaw_inertia(vehicle.chassis) / vehicle.mass;
  const double transfer = height / (standard_gravity * length);
  const double front_longitudinal = longitudinal_force < 0.0 ? vehicle.front_brake_share
                                                             : front_drive_share(vehicle, longitudinal_force, grip);
  return { .front = { .longitudinal = front_longitudinal,
             .lateral = to_rear / length,
             .yaw = (to_rear * to_rear + radius_squared) / length,
             .load = to_rear / length,
             .load_transfer = -transfer },
    .rear = { .longitudinal = 1.0 - front_longitudinal,
      .lateral = to_front / length,
      .yaw = (to_front * to_rear - radius_squared) / length,
      .load = to_front / length,
      .load_transfer = transfer } };
}

}// namespace control
