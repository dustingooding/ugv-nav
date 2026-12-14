#include "control/track_grip.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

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

namespace {
  // One half of a track patch, with what the measured forces fix of it.
  struct Half
  {
    Eigen::Vector2d offset;// from the center of mass
    double share{};// of the load of the vehicle
    double along{};
    double from_track_center{};// along x, from the load center of its track
  };

  // The halves of both tracks (left front, left rear, right front, right rear), and the sums that the tracks share.
  struct HalfPatchLayout
  {
    std::array<Half, 4> halves;
    double lateral{};// at the center of mass
    double scrub_moment{};
  };

  auto layout_halves(const TrackGripLayout& vehicle, const TrackForceReading& reading) -> std::optional<HalfPatchLayout>
  {
    const Eigen::Vector3d center = vehicle.chassis.center_of_mass.translation();
    // The lateral force at the center of mass, from the lateral force at base_link: a = a₀ + ṙ·cₓ − ω²·c_y.
    const double lateral = reading.lateral + reading.yaw_acceleration * center.x()
                           - reading.yaw_rate * reading.yaw_rate * center.y();
    const auto loads =
      track_loads(vehicle.chassis, vehicle.tracks, reading.normal_gravity, { reading.longitudinal, lateral });
    const double total_load = loads.left.front + loads.left.rear + loads.right.front + loads.right.rear;
    if (total_load <= 0.0) { return std::nullopt; }
    const double quarter = 0.25 * vehicle.tracks.contact_length;
    const auto track_halves = [&](const Eigen::Isometry3d& track, const AxlePair& track_load, double drive) {
      const Eigen::Vector2d middle = track.translation().head<2>() - center.head<2>();
      const double track_total = track_load.front + track_load.rear;
      const double front_part = track_total > 0.0 ? track_load.front / track_total : 0.5;
      const double load_center = quarter * (2.0 * front_part - 1.0);
      return std::array<Half, 2>{ Half{ .offset = middle + Eigen::Vector2d{ quarter, 0.0 },
                                    .share = track_load.front / total_load,
                                    .along = drive * front_part,
                                    .from_track_center = quarter - load_center },
        Half{ .offset = middle - Eigen::Vector2d{ quarter, 0.0 },
          .share = track_load.rear / total_load,
          .along = drive * (1.0 - front_part),
          .from_track_center = -quarter - load_center } };
    };
    const auto left = track_halves(vehicle.tracks.left, loads.left, reading.drives.left);
    const auto right = track_halves(vehicle.tracks.right, loads.right, reading.drives.right);
    HalfPatchLayout layout{ .halves = { left[0], left[1], right[0], right[1] }, .lateral = lateral, .scrub_moment = 0.0 };
    // The yaw moment about the center of mass that the scrub carries: k²·ṙ less the moment of the drives. The lateral
    // force adds its moment in forces_at, by the way that the tracks share it.
    double drive_moment = 0.0;
    for (const auto& half : layout.halves) { drive_moment -= half.offset.y() * half.along; }
    layout.scrub_moment = yaw_radius_squared(vehicle) * reading.yaw_acceleration - drive_moment;
    return layout;
  }

  // The forces of the halves when the left track carries `left_lateral` of the lateral force and `left_scrub` of the
  // scrub moment. In each track the lateral force shares by load.
  auto forces_at(const HalfPatchLayout& layout, double left_lateral, double left_scrub) -> std::array<HalfPatchForce, 4>
  {
    const auto& halves = layout.halves;
    std::array<double, 2> track_share{ halves[0].share + halves[1].share, halves[2].share + halves[3].share };
    std::array<double, 2> track_lateral{ left_lateral * layout.lateral, (1.0 - left_lateral) * layout.lateral };
    std::array<double, 2> lever{};
    double lateral_moment = 0.0;
    for (std::size_t i = 0; i < halves.size(); ++i) {
      const std::size_t track = i / 2;
      const double part = track_share[track] > 0.0 ? halves[i].share / track_share[track] : 0.0;
      lateral_moment += halves[i].offset.x() * track_lateral[track] * part;
      lever[track] += halves[i].share * halves[i].from_track_center * halves[i].from_track_center;
    }
    const double scrub_moment = layout.scrub_moment - lateral_moment;
    constexpr double least_lever = 1e-12;
    const double left_part = lever[0] <= least_lever ? 0.0 : (lever[1] <= least_lever ? 1.0 : left_scrub);
    const std::array<double, 2> per_lever{ lever[0] > least_lever ? left_part * scrub_moment / lever[0] : 0.0,
      lever[1] > least_lever ? (1.0 - left_part) * scrub_moment / lever[1] : 0.0 };
    std::array<HalfPatchForce, 4> forces;
    for (std::size_t i = 0; i < halves.size(); ++i) {
      const std::size_t track = i / 2;
      const double part = track_share[track] > 0.0 ? halves[i].share / track_share[track] : 0.0;
      const double scrub = per_lever[track] * halves[i].share * halves[i].from_track_center;
      forces[i] = { .force = { halves[i].along, track_lateral[track] * part + scrub }, .load_share = halves[i].share };
    }
    return forces;
  }

  auto hardest_of(const std::array<HalfPatchForce, 4>& halves) -> Eigen::Vector2d
  {
    Eigen::Vector2d hardest = Eigen::Vector2d::Zero();
    for (const auto& half : halves) {
      if (half.load_share <= 1e-9) { continue; }
      const Eigen::Vector2d felt = half.force / half.load_share;
      if (felt.norm() > hardest.norm()) { hardest = felt; }
    }
    return hardest;
  }

  // The argument in [low, high] that makes the convex function `cost` least: a golden-section search, which needs one
  // new value of the cost at each step.
  template<typename Cost> auto least(double low, double high, const Cost& cost) -> double
  {
    constexpr double ratio = 0.6180339887498949;// (√5 − 1) / 2
    constexpr int iterations = 25;
    double first = high - ratio * (high - low);
    double second = low + ratio * (high - low);
    double first_cost = cost(first);
    double second_cost = cost(second);
    for (int i = 0; i < iterations; ++i) {
      if (first_cost <= second_cost) {
        high = second;
        second = first;
        second_cost = first_cost;
        first = high - ratio * (high - low);
        first_cost = cost(first);
      } else {
        low = first;
        first = second;
        first_cost = second_cost;
        second = low + ratio * (high - low);
        second_cost = cost(second);
      }
    }
    return 0.5 * (low + high);
  }
}// namespace

namespace {
  // How the tracks share the lateral force and the scrub moment: the left track's parts (see forces_at).
  struct Split
  {
    double left_lateral{};
    double left_scrub{};
  };

  // The force of the hardest half is a convex function of the two shares, so nested searches find the least.
  // A track can carry lateral force against the other track, and scrub that the other track works against.
  auto least_split(const HalfPatchLayout& layout) -> Split
  {
    constexpr double low = -1.0;
    constexpr double high = 2.0;
    const auto best_scrub = [&](double left_lateral) {
      return least(low, high, [&](double left_scrub) { return hardest_of(forces_at(layout, left_lateral, left_scrub)).norm(); });
    };
    const double lateral_part = least(low, high, [&](double left_lateral) {
      return hardest_of(forces_at(layout, left_lateral, best_scrub(left_lateral))).norm();
    });
    return { .left_lateral = lateral_part, .left_scrub = best_scrub(lateral_part) };
  }

  auto felt_by(const HalfPatchForce& half) -> Eigen::Vector2d
  {
    return half.load_share <= 1e-9 ? Eigen::Vector2d::Zero() : Eigen::Vector2d{ half.force / half.load_share };
  }
}// namespace

auto half_patch_forces(const TrackGripLayout& vehicle, const TrackForceReading& reading) -> std::array<HalfPatchForce, 4>
{
  const auto layout = layout_halves(vehicle, reading);
  if (not layout) { return {}; }
  const auto split = least_split(*layout);
  return forces_at(*layout, split.left_lateral, split.left_scrub);
}

auto hardest_half_forces(const TrackGripLayout& vehicle,
  const TrackForceReading& demanded,
  const TrackForceReading& delivered) -> HardestHalfForces
{
  const auto delivered_layout = layout_halves(vehicle, delivered);
  const auto demanded_layout = layout_halves(vehicle, demanded);
  if (not delivered_layout or not demanded_layout) { return {}; }
  const auto split = least_split(*delivered_layout);
  const auto delivered_forces = forces_at(*delivered_layout, split.left_lateral, split.left_scrub);
  const auto demanded_forces = forces_at(*demanded_layout, split.left_lateral, split.left_scrub);
  std::size_t hardest = 0;
  for (std::size_t i = 1; i < delivered_forces.size(); ++i) {
    if (felt_by(delivered_forces[i]).norm() > felt_by(delivered_forces[hardest]).norm()) { hardest = i; }
  }
  return { .demanded = felt_by(demanded_forces[hardest]), .delivered = felt_by(delivered_forces[hardest]) };
}

auto hardest_half_force(const TrackGripLayout& vehicle, const TrackForceReading& reading) -> Eigen::Vector2d
{
  return hardest_of(half_patch_forces(vehicle, reading));
}

auto yaw_radius_squared(const TrackGripLayout& vehicle) -> double { return yaw_inertia(vehicle.chassis) / vehicle.mass; }

}// namespace control
