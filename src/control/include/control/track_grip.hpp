#pragma once

#include <array>

#include "control/chassis.hpp"
#include "control/track_drive_command.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// The layout of a vehicle on two tracks, as the controller and the planner know it: its frames, its mass and the
// cornering stiffness of its tracks.
struct TrackGripLayout
{
  Chassis chassis{};
  Tracks tracks{};
  double mass{ 1000.0 };// [kg]
  double cornering_stiffness{ 18.0 };// force per unit normal load, per radian of slip angle (see TractionCurve)

  auto operator==(const TrackGripLayout& other) const -> bool;
};

// [m²/s²] The yaw moment per unit mass that the ground puts on the tracks against a turn at `yaw_rate` and `speed`, on
// ground with `grip` [m/s²] (μ·g). Each half of a track patch meets the ground a quarter of the patch length L from the
// middle of the patch. The turn moves that point sideways at ω·L/4, so it slips at the slip angle atan(ω·L/(4·v)). The
// brush curve gives its force across the track. The sign of the moment is the sign of the yaw rate:
// - a wide turn: about C·g·κ·L²/16, with C the cornering stiffness and κ = ω/v,
// - a pivot or a tight turn: grip·L/4, with all contacts at the peak of their grip.
// At rest the scrub ramps in over the first 0.02 rad/s of yaw rate, so a yaw rate that dithers about zero scrubs little.
auto scrub_moment(const TrackGripLayout& vehicle, double grip, double yaw_rate, double speed) -> double;

// How the force along and across one track comes from the motion of the vehicle, per unit mass of the vehicle. The slip
// stiffness of a track is proportional to its load, so the tracks share the drive, the braking and the side force by
// their loads. A turn needs a difference of track forces in addition:
// - its share: load + load_transfer × the force of both tracks across the body,
// - along the track: its share × the force of both tracks along the body (drive positive, braking negative) + moment ×
//   the yaw moment that the track works against: scrub × the scrub moment (see scrub_moment) plus k²·ṙ, with k² the
//   yaw inertia per unit mass and ṙ the yaw acceleration,
// - across the track: its share × the force of both tracks across the body,
// - its grip: its share × the grip of the whole vehicle.
// A track that drives at its grip slides along its length. Its force then turns along the track, and its own scrub
// goes nearly to zero. Thus at its grip, a track works against only the scrub of the other track: scrub is the load of
// the other track.
// With y_l, y_r and y_c the lateral positions of the left track, the right track and the center of mass, w = y_l − y_r
// and h the height of the center of mass above the tracks:
// - left: load (y_c − y_r)/w, load_transfer −h/(g·w), moment −1/w, scrub (y_l − y_c)/w,
// - right: load (y_l − y_c)/w, load_transfer h/(g·w), moment 1/w, scrub (y_c − y_r)/w.
struct TrackShare
{
  double load{};
  double load_transfer{};
  double moment{};
  double scrub{};

  // Its share of the forces of both tracks while they pass `lateral_force` across the body. At least zero.
  [[nodiscard]] auto share(double lateral_force) const -> double;
};

struct TrackShares
{
  TrackShare left;
  TrackShare right;

  [[nodiscard]] auto both() const -> std::array<TrackShare, 2> { return { left, right }; }
};

auto track_shares(const TrackGripLayout& vehicle) -> TrackShares;

// The motion of the body that the tracks carry: the ground speed [m/s], the yaw rate [rad/s] and the yaw acceleration
// [rad/s²].
struct TurnMotion
{
  double speed{};
  double yaw_rate{};
  double yaw_acceleration{};
};

// The force of the vehicle as the track that works hardest feels it, in the turn `motion` on ground with `grip`: the
// force of that track (see TrackShare) divided by its share, along and across the body. Thus it uses the same fraction
// of the grip of the whole vehicle as that track uses of its own grip. `force` is the force of both tracks [m/s²], along
// and across the body.
auto hardest_track_force(const TrackGripLayout& vehicle, double grip, const Eigen::Vector2d& force, const TurnMotion& motion)
  -> Eigen::Vector2d;

// [m/s²] The grip at which the track that works hardest is at its grip, while the tracks pass `force` in the turn
// `motion`. The scrub grows with the grip, so a fixed-point iteration finds it.
auto grip_at_track_limit(const TrackGripLayout& vehicle, const Eigen::Vector2d& force, const TurnMotion& motion) -> double;

// What the sensors read of the forces of the tracks on the ground, per unit mass of the vehicle:
// - drives: the drive of each track along its length, from the torque sensor of its motor,
// - longitudinal: the ground force along the body, which moves load between the front and rear halves of the patches:
//   the IMU longitudinal acceleration less the pull of the slope along the body,
// - lateral: the force of all tracks across the body, at base_link: the IMU lateral acceleration less the pull of the
//   side slope,
// - yaw_rate and yaw_acceleration: from the gyro,
// - normal_gravity: the gravity that pushes the vehicle onto the ground.
struct TrackForceReading
{
  TrackDrives drives{};
  double longitudinal{};
  double lateral{};
  double yaw_rate{};
  double yaw_acceleration{};
  double normal_gravity{ standard_gravity };
};

// The force of each half of each track patch, as the plant has them: each half meets the ground at its middle, a
// quarter of the patch length from the middle of the patch, with the load that the load transfer gives it.
// - Along: the drive of its track, shared between the halves by their loads.
// - Across: a share of the lateral force at the center of mass, plus its scrub. The scrub carries the yaw moment that
//   the drives, the lateral force and the yaw acceleration (k²·ṙ) leave. In each track it pushes the ends of the patch
//   to opposite sides, in proportion to the load of each half times its distance from the load center of the track.
// The measured forces fix only the sums. The tracks share the lateral force and the scrub moment in the way that needs
// the least grip: a track whose friction circle the drive fills carries less of them. The scrub thus comes from the
// measured forces only. It does not assume a grip.
struct HalfPatchForce
{
  Eigen::Vector2d force{ Eigen::Vector2d::Zero() };// [m/s²] along and across the track, per unit mass of the vehicle
  double load_share{};// its fraction of the load of the vehicle
};

auto half_patch_forces(const TrackGripLayout& vehicle, const TrackForceReading& reading) -> std::array<HalfPatchForce, 4>;

// [m/s²] The force of the half that works hardest (see half_patch_forces), divided by its load share: the force of the
// whole vehicle at which all of it would use the same fraction of the grip as that half uses of its own. Its magnitude
// is the least grip that can carry the measured forces.
auto hardest_half_force(const TrackGripLayout& vehicle, const TrackForceReading& reading) -> Eigen::Vector2d;

// The demanded and the delivered force of one half, for the grip estimator to compare. The hardest half of each reading
// on its own can be a different half, or the same forces split another way, with about the same magnitude: their
// components then differ with no shortfall. So both readings use the half and the split of the delivered reading.
struct HardestHalfForces
{
  Eigen::Vector2d demanded{ Eigen::Vector2d::Zero() };// [m/s²] as hardest_half_force gives it
  Eigen::Vector2d delivered{ Eigen::Vector2d::Zero() };
};

auto hardest_half_forces(const TrackGripLayout& vehicle,
  const TrackForceReading& demanded,
  const TrackForceReading& delivered) -> HardestHalfForces;

// [m²/s²] The yaw inertia per unit mass about the center of mass, k².
auto yaw_radius_squared(const TrackGripLayout& vehicle) -> double;

}// namespace control
