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

auto track_width(const Tracks& tracks) -> double
{
  return tracks.left.translation().y() - tracks.right.translation().y();
}

// Roll balance about the center of mass, the same as the pitch balance of `axle_loads`:
// N_left · w = N · (y_cm − y_right) − h · F_y.
auto track_loads(const Chassis& chassis, const Tracks& tracks, double normal_gravity, const Eigen::Vector2d& ground_force)
  -> TrackLoads
{
  const Eigen::Vector3d center = chassis.center_of_mass.translation();
  const Eigen::Vector3d left = tracks.left.translation();
  const Eigen::Vector3d right = tracks.right.translation();
  const double height = center.z() - 0.5 * (left.z() + right.z());
  const double left_load =
    std::clamp((normal_gravity * (center.y() - right.y()) - height * ground_force.y()) / track_width(tracks),
      0.0,
      normal_gravity);
  const double quarter = 0.25 * tracks.contact_length;
  const auto halves = [&](const Eigen::Isometry3d& track, double load) {
    const Eigen::Vector3d middle = track.translation();
    const Axles ends{ .front = pose_at(middle.x() + quarter, middle.y(), middle.z()),
      .rear = pose_at(middle.x() - quarter, middle.y(), middle.z()) };
    const auto shares = axle_loads(chassis, ends, normal_gravity, ground_force.x());
    return AxlePair{ .front = load * shares.front / normal_gravity, .rear = load * shares.rear / normal_gravity };
  };
  if (normal_gravity <= 0.0) { return {}; }
  return { .left = halves(tracks.left, left_load), .right = halves(tracks.right, normal_gravity - left_load) };
}

}// namespace control
