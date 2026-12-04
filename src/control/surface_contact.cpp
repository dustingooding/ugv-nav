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

  // Below this speed, slip is measured against this speed, so slip ratios and angles stay finite at rest.
  constexpr double slip_reference_speed = 1.0;

  auto slip_reference(double ground_speed, double wheel_speed) -> double
  {
    return std::max({ std::abs(ground_speed), std::abs(wheel_speed), slip_reference_speed });
  }

  struct TireForce
  {
    double drive{};
    double lateral{};
  };

  // Slip ratio and slip angle at which the tire grips hardest on ground with friction coefficient `mu`.
  struct PeakSlip
  {
    double ratio{};
    double angle{};
  };

  auto peak_slip(const TractionCurve& traction, double mu) -> PeakSlip
  {
    return { .ratio = 3.0 * mu / traction.longitudinal_stiffness, .angle = 3.0 * mu / traction.cornering_stiffness };
  }

  // The fraction of the grip that a sliding tire passes at `slip` (a fraction of the peak slip). A slide starts only
  // when the demand is more than the grip. Thus the force stays at the peak until the slip passes the peak slip (below
  // that, the brush curve of a gripping tire applies). Then it falls toward the sliding grip.
  auto sliding_fraction_at(double slip, const TractionCurve& traction) -> double
  {
    if (slip <= 1.0) { return 1.0; }
    return traction.sliding_fraction + (1.0 - traction.sliding_fraction) / slip;
  }

  // The slip velocity along the heading (wheel speed − ground speed) that a gripping tire needs to pass `force`. This
  // is the inverse of the brush curve, applied along the force direction.
  auto gripping_slip(const TireForce& force, double grip, const PeakSlip& peak, double reference) -> double
  {
    const double magnitude = std::hypot(force.drive, force.lateral);
    if (magnitude < 1e-12 or grip <= 0.0) { return 0.0; }
    const double used = std::min(1.0, magnitude / grip);
    const double slip = 1.0 - std::cbrt(1.0 - used);
    return slip * (force.drive / magnitude) * peak.ratio * reference;
  }

  // The sliding force of spinning or locked wheels, or of tracks:
  // - Each slip (along and across the heading) is divided by its peak slip. Together they set the force direction.
  // - How far the slip is past the peak sets the fraction of the grip that the tire passes.
  // - With no slip, the force points in the direction that stops the slide.
  auto sliding_force(double ground_speed,
    double wheel_speed,
    double lateral_speed,
    const TireForce& wanted,
    double grip,
    const PeakSlip& peak,
    const TractionCurve& traction) -> TireForce
  {
    const double reference = slip_reference(ground_speed, wheel_speed);
    const double along = (wheel_speed - ground_speed) / (reference * peak.ratio);
    const double across = -lateral_speed / (reference * std::tan(peak.angle));
    const double slip = std::hypot(along, across);
    if (slip < 1e-9) {
      const double wanted_magnitude = std::max(std::hypot(wanted.drive, wanted.lateral), 1e-12);
      return { .drive = grip * wanted.drive / wanted_magnitude, .lateral = grip * wanted.lateral / wanted_magnitude };
    }
    const double strength = sliding_fraction_at(slip, traction);
    return { .drive = strength * grip * along / slip, .lateral = strength * grip * across / slip };
  }

  // A body that slides sideways on wheels that still roll. The small inertia of the wheels balances their torque at
  // once. Thus they find the slip along the heading at which the sliding tire passes exactly the drive. The rest of the
  // sliding force acts across. Returns nothing when the drive is more than the sliding tire can pass: the wheels spin
  // or lock.
  struct RollingSlide
  {
    TireForce force;
    double slip_velocity{};// wheel minus ground speed
  };

  auto rolling_slide(double lateral_speed,
    double reference,
    const TireForce& wanted,
    double grip,
    const PeakSlip& peak,
    const TractionCurve& traction) -> std::optional<RollingSlide>
  {
    const double request = wanted.drive;
    const double across = -lateral_speed / (reference * std::tan(peak.angle));
    if (std::abs(across) < 1e-9) {
      // No sideways slip points the force yet. The drive gets the force it asks for. The rest acts toward the wanted
      // slide.
      if (std::abs(request) >= grip) { return std::nullopt; }
      const double lateral = std::copysign(std::sqrt(grip * grip - request * request), wanted.lateral);
      return RollingSlide{ .force = { .drive = request, .lateral = lateral }, .slip_velocity = 0.0 };
    }
    // The force along the heading at the slip `along` (a fraction of the peak slip), with the given slip across.
    const auto along_force = [&](double along) {
      const double slip = std::hypot(along, across);
      return sliding_fraction_at(slip, traction) * grip * along / slip;
    };
    // The force along the heading rises with the slip to a maximum, then falls toward the sliding grip. Find the
    // maximum.
    constexpr int samples = 200;
    constexpr double widest = 1e3;
    double strongest_slip = 0.0;
    double strongest = 0.0;
    for (int i = 0; i <= samples; ++i) {
      const double along = 1e-3 * std::pow(widest / 1e-3, static_cast<double>(i) / samples);
      if (const double force = along_force(along); force > strongest) {
        strongest = force;
        strongest_slip = along;
      }
    }
    if (std::abs(request) > strongest) { return std::nullopt; }
    double low = 0.0;
    double high = strongest_slip;
    constexpr int bisections = 60;
    for (int i = 0; i < bisections; ++i) {
      const double middle = 0.5 * (low + high);
      (along_force(middle) < std::abs(request) ? low : high) = middle;
    }
    const double along = std::copysign(0.5 * (low + high), request);
    const double slip = std::hypot(along, across);
    return RollingSlide{ .force = { .drive = request, .lateral = sliding_fraction_at(slip, traction) * grip * across / slip },
      .slip_velocity = along * peak.ratio * reference };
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

  // Torque-driven wheels:
  // - While they grip, they turn faster or slower than the ground by the slip that their force needs.
  // - In a sideways slide, they roll at the slip that balances them.
  // - Torque that the tire cannot pass spins them past the peak slip, or slows them to a lock. They roll again when the
  //   drag of the tire brings them back below it.
  void update_wheel_speed(ContactState& state,
    double previous_slip,
    bool grips,
    std::optional<double> rolling_slip,
    const TireForce& passed,
    double unpassed_drive,
    double grip,
    const PeakSlip& peak,
    const TractionCurve& traction,
    double max_speed,
    const Terrain& terrain,
    double dt)
  {
    const double ground_speed = forward_speed(state, terrain);
    const auto grip_again = [&] {
      const double reference = slip_reference(ground_speed, ground_speed);
      state.wheel_speed = std::clamp(ground_speed + gripping_slip(passed, grip, peak, reference), 0.0, max_speed);
      state.wheels_slipping = false;
    };
    if (grips) {
      grip_again();
      return;
    }
    if (rolling_slip) {
      state.wheel_speed = std::clamp(ground_speed + *rolling_slip, 0.0, max_speed);
      state.wheels_slipping = false;
      return;
    }
    const double spun_slip = previous_slip + unpassed_drive / traction.wheel_inertia_ratio * dt;
    state.wheel_speed = std::clamp(ground_speed + spun_slip, 0.0, max_speed);
    const double slip = state.wheel_speed - ground_speed;
    // A slide ends when the drag of the tire brings the slip back through zero.
    const bool reversed = state.wheels_slipping and previous_slip * slip < 0.0;
    const bool past_peak = std::abs(slip) > peak.ratio * slip_reference(ground_speed, state.wheel_speed);
    const bool spinning_further = std::abs(slip) > std::abs(previous_slip);
    state.wheels_slipping = not reversed and (past_peak or spinning_further);
    if (not state.wheels_slipping) { grip_again(); }
  }

  // Friction stops a slip. Within one step it cannot reverse the slip.
  auto at_most(double force, double wanted) -> double { return std::clamp(force, std::min(0.0, wanted), std::max(0.0, wanted)); }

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
    const auto rolling = tracks or state.wheels_slipping
                           ? std::nullopt
                           : rolling_slide(lateral_speed, slip_reference(ground_speed, ground_speed), wanted, grip, peak, traction);
    if (rolling) {
      tire = rolling->force;
      rolling_slip = rolling->slip_velocity;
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
    update_wheel_speed(
      state, previous_slip, grips, rolling_slip, tire, input.drive - drive, grip, peak, traction, max_speed, terrain, dt);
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
