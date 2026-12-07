#include "control/track_grip.hpp"

#include <algorithm>
#include <cmath>

#include "control/vehicle_state.hpp"

namespace control {

auto TrackGripLayout::operator==(const TrackGripLayout& other) const -> bool
{
  return chassis.center_of_mass.matrix() == other.chassis.center_of_mass.matrix()
         and chassis.inertia == other.chassis.inertia and chassis.imu.matrix() == other.chassis.imu.matrix()
         and tracks.left.matrix() == other.tracks.left.matrix() and tracks.right.matrix() == other.tracks.right.matrix()
         and tracks.contact_length == other.tracks.contact_length and mass == other.mass
         and cornering_stiffness == other.cornering_stiffness;
}

// The ground under a track shears in proportion to the distance that the track moves over it. The slip of a contact
// across the track reaches the peak of the brush curve at tan(3μ/C) times the speed.
auto scrub_moment(const TrackGripLayout& vehicle, double grip, double yaw_rate, double speed) -> double
{
  if (grip <= 0.0 or yaw_rate == 0.0) { return 0.0; }
  const double quarter = 0.25 * vehicle.tracks.contact_length;
  const double peak_angle = 3.0 * grip / (standard_gravity * vehicle.cornering_stiffness);
  const double peak_slip = std::tan(std::min(peak_angle, 1.5)) * std::abs(speed);
  const double slip = std::abs(yaw_rate) * quarter;
  const double fraction = slip >= peak_slip ? 1.0 : slip / peak_slip;
  const double used = 1.0 - std::pow(1.0 - fraction, 3.0);
  // At rest the scrub steps to its full value at ω = 0. Like rolling resistance, it ramps in over a small yaw rate.
  constexpr double onset_yaw_rate = 0.02;// [rad/s]
  const double onset = std::tanh(std::abs(yaw_rate) / onset_yaw_rate);
  return std::copysign(grip * quarter * used * onset, yaw_rate);
}

auto TrackShare::share(double lateral_force) const -> double { return std::max(0.0, load + load_transfer * lateral_force); }

auto track_shares(const TrackGripLayout& vehicle) -> TrackShares
{
  const Eigen::Vector3d center = vehicle.chassis.center_of_mass.translation();
  const Eigen::Vector3d left = vehicle.tracks.left.translation();
  const Eigen::Vector3d right = vehicle.tracks.right.translation();
  const double width = track_width(vehicle.tracks);
  const double to_left = left.y() - center.y();
  const double to_right = center.y() - right.y();
  const double height = center.z() - 0.5 * (left.z() + right.z());
  const double transfer = height / (standard_gravity * width);
  return { .left = { .load = to_right / width, .load_transfer = -transfer, .moment = -1.0 / width, .scrub = to_left / width },
    .right = { .load = to_left / width, .load_transfer = transfer, .moment = 1.0 / width, .scrub = to_right / width } };
}

auto hardest_track_force(const TrackGripLayout& vehicle, double grip, const Eigen::Vector2d& force, const TurnMotion& motion)
  -> Eigen::Vector2d
{
  const double scrub = scrub_moment(vehicle, grip, motion.yaw_rate, motion.speed);
  const double inertial_moment = yaw_radius_squared(vehicle) * motion.yaw_acceleration;
  Eigen::Vector2d hardest = force;
  double most = -1.0;
  for (const auto& track : track_shares(vehicle).both()) {
    const double share = track.share(force.y());
    if (share <= 1e-9) { continue; }
    const double moment = track.scrub * scrub + inertial_moment;
    const Eigen::Vector2d felt{ force.x() + track.moment * moment / share, force.y() };
    if (felt.norm() > most) {
      most = felt.norm();
      hardest = felt;
    }
  }
  return hardest;
}

auto grip_at_track_limit(const TrackGripLayout& vehicle, const Eigen::Vector2d& force, const TurnMotion& motion) -> double
{
  double grip = force.norm();
  constexpr int iterations = 30;
  for (int i = 0; i < iterations; ++i) { grip = hardest_track_force(vehicle, grip, force, motion).norm(); }
  return grip;
}

auto yaw_radius_squared(const TrackGripLayout& vehicle) -> double { return yaw_inertia(vehicle.chassis) / vehicle.mass; }

}// namespace control
