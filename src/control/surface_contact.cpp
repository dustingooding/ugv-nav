#include "control/surface_contact.hpp"

#include <algorithm>
#include <cmath>

namespace control {

namespace {
  // Rolling resistance ramps in over this speed instead of switching on, keeping the dynamics smooth at rest.
  constexpr double rolling_onset_speed = 0.1;

  const Eigen::Vector3d gravity{ 0.0, 0.0, -standard_gravity };

  auto frame_at(const ContactState& state, const Terrain& terrain) -> ContactFrame
  {
    return contact_frame(terrain, state.position.x(), state.position.y(), state.yaw);
  }

  auto tangential(const Eigen::Vector3d& vector, const Eigen::Vector3d& normal) -> Eigen::Vector3d
  {
    return vector - vector.dot(normal) * normal;
  }

  // Forward-only, within the top speed.
  auto limit_forward_speed(Eigen::Vector3d velocity, const Eigen::Vector3d& forward, double max_speed) -> Eigen::Vector3d
  {
    const double speed = velocity.dot(forward);
    return velocity + (std::clamp(speed, 0.0, max_speed) - speed) * forward;
  }

  // Below this speed slip is measured against it, so that slip ratios and angles stay finite at rest.
  constexpr double slip_reference_speed = 1.0;

  struct TyreForce
  {
    double drive{};
    double lateral{};
  };

  // The sliding force: the slip along and across the heading, each over the slip at which the tyre grips hardest, sets
  // the force's direction; how far past that peak it slides sets how much of the grip is left. With no slip to point
  // it, the force takes the direction of the one that would stop the slide.
  auto sliding_force(double ground_speed,
    double wheel_speed,
    double lateral_speed,
    const TyreForce& wanted,
    double grip,
    const TractionCurve& traction) -> TyreForce
  {
    const double reference = std::max({ std::abs(ground_speed), std::abs(wheel_speed), slip_reference_speed });
    const double along = (wheel_speed - ground_speed) / (reference * traction.peak_slip_ratio);
    const double across = -lateral_speed / (reference * std::tan(traction.peak_slip_angle));
    const double slip = std::hypot(along, across);
    const double strength =
      slip <= 1.0 ? 1.0 : traction.sliding_fraction + (1.0 - traction.sliding_fraction) / slip;
    if (slip < 1e-9) {
      const double wanted_magnitude = std::max(std::hypot(wanted.drive, wanted.lateral), 1e-12);
      return { .drive = grip * wanted.drive / wanted_magnitude, .lateral = grip * wanted.lateral / wanted_magnitude };
    }
    return { .drive = strength * grip * along / slip, .lateral = strength * grip * across / slip };
  }

  // Torque-driven wheels roll with the ground while they grip, their rotating mass counted in the vehicle's. Torque the
  // tyre cannot pass on spins them up past the ground, or down to a lock, until the tyre's drag brings them back to the
  // ground speed and they grip again.
  void update_wheel_speed(ContactState& state,
    double previous_slip,
    bool grips,
    double unpassed_drive,
    const TractionCurve& traction,
    double max_speed,
    const Terrain& terrain,
    double dt)
  {
    const double ground_speed = forward_speed(state, terrain);
    const double spun_slip = previous_slip + unpassed_drive / traction.wheel_inertia_ratio * dt;
    state.wheel_speed = std::clamp(ground_speed + spun_slip, 0.0, max_speed);
    const double slip = state.wheel_speed - ground_speed;
    const bool slip_reversed = previous_slip * slip < 0.0;
    state.wheels_slipping = not grips and not slip_reversed and std::abs(slip) > 1e-9;
    if (not state.wheels_slipping) { state.wheel_speed = ground_speed; }
  }

  // Friction stops a slip; it never drives it the other way within a step.
  auto at_most(double force, double wanted) -> double { return std::clamp(force, std::min(0.0, wanted), std::max(0.0, wanted)); }

  auto steered_yaw_rate(const ContactInput& input, double grip, double speed) -> double
  {
    if (not input.steered) { return input.yaw_rate; }
    const double drive = std::clamp(input.drive, -grip, grip);
    const double cornering = std::sqrt(std::max(0.0, grip * grip - drive * drive));
    const double max_yaw_rate = cornering / std::max(speed, 1e-6);
    return std::clamp(input.yaw_rate, -max_yaw_rate, max_yaw_rate);
  }
}// namespace

auto contact_frame(const Terrain& terrain, double x, double y, double yaw) -> ContactFrame
{
  const auto slope = terrain.gradient(x, y);
  const Eigen::Vector3d normal = Eigen::Vector3d{ -slope.east, -slope.north, 1.0 }.normalized();
  const Eigen::Vector3d heading{ std::cos(yaw), std::sin(yaw), 0.0 };
  const Eigen::Vector3d forward = tangential(heading, normal).normalized();
  return { .normal = normal, .forward = forward, .left = normal.cross(forward) };
}

auto make_contact_state(const Terrain& terrain, const VehicleState& pose) -> ContactState
{
  const auto frame = contact_frame(terrain, pose.x, pose.y, pose.yaw);
  return { .position = { pose.x, pose.y, terrain.height(pose.x, pose.y) },
    .velocity = pose.speed * frame.forward,
    .yaw = pose.yaw,
    .wheel_speed = pose.speed };
}

auto forward_speed(const ContactState& state, const Terrain& terrain) -> double
{
  return state.velocity.dot(frame_at(state, terrain).forward);
}

auto lateral_slip(const ContactState& state, const Terrain& terrain) -> double
{
  return state.velocity.dot(frame_at(state, terrain).left);
}

auto to_pose(const ContactState& state, const Terrain& terrain) -> VehicleState
{
  return { .x = state.position.x(),
    .y = state.position.y(),
    .yaw = state.yaw,
    .speed = forward_speed(state, terrain) };
}

auto step_contact(ContactState& state,
  const ContactInput& input,
  const Terrain& terrain,
  const VehicleBody& body,
  const TractionCurve& traction,
  double max_speed,
  double dt) -> ContactStep
{
  const double previous_speed = forward_speed(state, terrain);
  const Eigen::Vector3d& velocity = state.velocity;
  const double normal_load = -gravity.dot(frame_at(state, terrain).normal);
  const double grip = body.traction_coefficient * normal_load;

  const double yaw_rate = steered_yaw_rate(input, grip, velocity.norm());
  state.yaw += yaw_rate * dt;
  const auto frame = frame_at(state, terrain);
  const Eigen::Vector3d gravity_in_plane = tangential(gravity, frame.normal);
  const double rolling =
    body.rolling_resistance * normal_load * std::tanh(std::max(0.0, velocity.dot(frame.forward)) / rolling_onset_speed);
  const Eigen::Vector3d drag = -0.5 * air_density * body.drag_area * velocity.norm() * velocity / body.mass;
  // Everything but the tyre force.
  const Eigen::Vector3d other = gravity_in_plane - rolling * frame.forward + drag;

  const double ground_speed = velocity.dot(frame.forward);
  const double lateral_speed = velocity.dot(frame.left);
  const bool tracks = input.forward_speed.has_value();
  if (tracks) { state.wheel_speed = *input.forward_speed; }
  if (not tracks and not state.wheels_slipping) { state.wheel_speed = ground_speed; }
  const double previous_slip = state.wheel_speed - ground_speed;
  // The force that would leave no slip at the end of the step.
  const TyreForce wanted{ .drive = tracks ? (state.wheel_speed - ground_speed) / dt - other.dot(frame.forward) : input.drive,
    .lateral = -lateral_speed / dt - other.dot(frame.left) };
  const bool grips = (tracks or not state.wheels_slipping) and std::hypot(wanted.drive, wanted.lateral) <= grip;

  TyreForce tyre = wanted;
  if (not grips) {
    tyre = sliding_force(ground_speed, state.wheel_speed, lateral_speed, wanted, grip, traction);
    tyre.lateral = at_most(tyre.lateral, wanted.lateral);
    if (tracks) { tyre.drive = at_most(tyre.drive, wanted.drive); }
  }
  const auto [drive, lateral] = tyre;

  const Eigen::Vector3d acceleration = other + drive * frame.forward + lateral * frame.left;
  const Eigen::Vector3d new_velocity =
    limit_forward_speed(tangential(velocity + acceleration * dt, frame.normal), frame.forward, max_speed);
  const Eigen::Vector3d delivered = (new_velocity - velocity) / dt;

  state.position += new_velocity * dt;
  state.position.z() = terrain.height(state.position.x(), state.position.y());
  state.velocity = tangential(new_velocity, frame_at(state, terrain).normal);
  if (not tracks) { update_wheel_speed(state, previous_slip, grips, input.drive - drive, traction, max_speed, terrain, dt); }

  return { .drive = drive,
    .net_acceleration = (forward_speed(state, terrain) - previous_speed) / dt,
    .imu = { .longitudinal_acceleration = delivered.dot(frame.forward),
      .lateral_acceleration = delivered.dot(frame.left),
      .yaw_rate = yaw_rate,
      .lateral_gravity = gravity_in_plane.dot(frame.left) } };
}

}// namespace control
