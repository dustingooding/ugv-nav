#include "control/surface_contact.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace control {

namespace {
  // Rolling resistance increases linearly from zero to its full value over this speed. This keeps the dynamics smooth
  // at rest.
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

  // Forward only, within the top speed.
  auto limit_forward_speed(Eigen::Vector3d velocity, const Eigen::Vector3d& forward, double max_speed) -> Eigen::Vector3d
  {
    const double speed = velocity.dot(forward);
    return velocity + (std::clamp(speed, 0.0, max_speed) - speed) * forward;
  }

  // The drive that a speed-driven track passes while it grips. In one step the ground speed reaches the track speed
  // minus the slip that the drive needs. Returns nothing when no drive within the grip agrees with that.
  auto gripping_track_drive(double ground_speed,
    double track_speed,
    double other_forward,
    double lateral,
    double grip,
    const PeakSlip& peak,
    double dt) -> std::optional<double>
  {
    if (std::abs(lateral) > grip) { return std::nullopt; }
    const double limit = std::sqrt(grip * grip - lateral * lateral);
    const auto shortfall = [&](double drive) {
      const double reached = ground_speed + (other_forward + drive) * dt;
      const double reference = slip_reference(reached, track_speed);
      return reached + gripping_slip({ .drive = drive, .lateral = lateral }, grip, peak, reference) - track_speed;
    };
    if (shortfall(limit) < 0.0 or shortfall(-limit) > 0.0) { return std::nullopt; }
    double low = -limit;
    double high = limit;
    constexpr int bisections = 50;
    for (int i = 0; i < bisections; ++i) {
      const double middle = 0.5 * (low + high);
      (shortfall(middle) < 0.0 ? low : high) = middle;
    }
    return 0.5 * (low + high);
  }

  // The tires turn the velocity of the body with their cornering force. The pull of a side slope (`lateral_gravity`,
  // positive to the left) adds to this force. Thus a turn down the slope needs less tire force, and a turn up it more.
  auto steered_yaw_rate(const ContactInput& input, double grip, double speed, double lateral_gravity) -> double
  {
    if (not input.steered) { return input.yaw_rate; }
    const double drive = std::clamp(input.drive, -grip, grip);
    const double cornering = std::sqrt(std::max(0.0, grip * grip - drive * drive));
    const double moving = std::max(speed, 1e-6);
    const double fastest_right = (lateral_gravity - cornering) / moving;
    const double fastest_left = (lateral_gravity + cornering) / moving;
    // The slope alone pulls harder than the turn. The tires hold back what they can, and the body slides.
    return std::clamp(input.yaw_rate, std::min(fastest_right, 0.0), std::max(fastest_left, 0.0));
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
  const auto frame_before = frame_at(state, terrain);
  const double normal_load = -gravity.dot(frame_before.normal);
  const double grip = body.traction_coefficient * normal_load;

  const double lateral_gravity = tangential(gravity, frame_before.normal).dot(frame_before.left);
  const double yaw_rate = steered_yaw_rate(input, grip, velocity.norm(), lateral_gravity);
  state.yaw += yaw_rate * dt;
  const auto frame = frame_at(state, terrain);
  const Eigen::Vector3d gravity_in_plane = tangential(gravity, frame.normal);
  const double rolling =
    body.rolling_resistance * normal_load * std::tanh(std::max(0.0, velocity.dot(frame.forward)) / rolling_onset_speed);
  const Eigen::Vector3d drag = -0.5 * air_density * body.drag_area * velocity.norm() * velocity / body.mass;
  // All forces except the tire force.
  const Eigen::Vector3d other = gravity_in_plane - rolling * frame.forward + drag;

  const double ground_speed = velocity.dot(frame.forward);
  const double lateral_speed = velocity.dot(frame.left);
  const auto peak = peak_slip(traction, body.traction_coefficient);
  const bool tracks = input.forward_speed.has_value();
  if (tracks) { state.wheel_speed = *input.forward_speed; }
  const double previous_slip = state.wheel_speed - ground_speed;
  // The lateral force that leaves no slip across the heading at the end of the step.
  const double wanted_lateral = -lateral_speed / dt - other.dot(frame.left);

  bool grips = false;
  TireForce wanted{ .drive = input.drive, .lateral = wanted_lateral };
  if (tracks) {
    const auto track_drive =
      gripping_track_drive(ground_speed, state.wheel_speed, other.dot(frame.forward), wanted_lateral, grip, peak, dt);
    grips = track_drive.has_value();
    wanted.drive = track_drive.value_or((state.wheel_speed - ground_speed) / dt - other.dot(frame.forward));
  } else {
    grips = not state.wheels_slipping and std::hypot(wanted.drive, wanted.lateral) <= grip;
  }

  TireForce tire = wanted;
  std::optional<double> rolling_slip;
  if (not grips) {
    const auto rolling_wheels = tracks or state.wheels_slipping
                           ? std::nullopt
                           : rolling_slide(lateral_speed, slip_reference(ground_speed, ground_speed), wanted, grip, peak, traction);
    if (rolling_wheels) {
      tire = rolling_wheels->force;
      rolling_slip = rolling_wheels->slip_velocity;
    } else {
      tire = sliding_force(ground_speed, state.wheel_speed, lateral_speed, wanted, grip, peak, traction);
    }
    tire.lateral = at_most(tire.lateral, wanted.lateral);
    if (tracks) { tire.drive = at_most(tire.drive, wanted.drive); }
  }
  const auto [drive, lateral] = tire;

  const Eigen::Vector3d acceleration = other + drive * frame.forward + lateral * frame.left;
  const Eigen::Vector3d new_velocity =
    limit_forward_speed(tangential(velocity + acceleration * dt, frame.normal), frame.forward, max_speed);
  const Eigen::Vector3d delivered = (new_velocity - velocity) / dt;

  state.position += new_velocity * dt;
  state.position.z() = terrain.height(state.position.x(), state.position.y());
  state.velocity = tangential(new_velocity, frame_at(state, terrain).normal);
  if (not tracks) {
    WheelState wheel{ .speed = state.wheel_speed, .slipping = state.wheels_slipping };
    update_wheel_speed(wheel,
      { .ground_speed = forward_speed(state, terrain),
        .previous_slip = previous_slip,
        .grips = grips,
        .rolling_slip = rolling_slip,
        .passed = tire,
        .unpassed_drive = input.drive - drive,
        .grip = grip,
        .peak = peak,
        .inertia_ratio = traction.wheel_inertia_ratio,
        .max_speed = max_speed },
      dt);
    state.wheel_speed = wheel.speed;
    state.wheels_slipping = wheel.slipping;
  }

  return { .drive = drive,
    .net_acceleration = (forward_speed(state, terrain) - previous_speed) / dt,
    .imu = { .longitudinal_acceleration = delivered.dot(frame.forward),
      .lateral_acceleration = delivered.dot(frame.left),
      .yaw_rate = yaw_rate,
      .lateral_gravity = gravity_in_plane.dot(frame.left),
      .normal_gravity = normal_load } };
}

}// namespace control
