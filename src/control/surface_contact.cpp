#include "control/surface_contact.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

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

  auto slip_reference(double ground_speed, double wheel_speed) -> double
  {
    return std::max({ std::abs(ground_speed), std::abs(wheel_speed), slip_reference_speed });
  }

  struct TyreForce
  {
    double drive{};
    double lateral{};
  };

  // Slip ratio and slip angle at which the tyre grips hardest on ground of friction coefficient `mu`.
  struct PeakSlip
  {
    double ratio{};
    double angle{};
  };

  auto peak_slip(const TractionCurve& traction, double mu) -> PeakSlip
  {
    return { .ratio = 3.0 * mu / traction.longitudinal_stiffness, .angle = 3.0 * mu / traction.cornering_stiffness };
  }

  // Fraction of the grip a sliding tyre passes at `slip`, the slip as a fraction of the peak slip. A slide begins only
  // once the tyre is asked for more than its grip, so it holds the peak until its slip passes the peak slip (below it,
  // the gripping tyre's brush curve applies), then falls toward the sliding grip.
  auto sliding_fraction_at(double slip, const TractionCurve& traction) -> double
  {
    if (slip <= 1.0) { return 1.0; }
    return traction.sliding_fraction + (1.0 - traction.sliding_fraction) / slip;
  }

  // Slip velocity along the heading (wheel minus ground speed) a gripping tyre needs to pass `force`: the inverse of
  // the brush curve, shared out along the force's direction.
  auto gripping_slip(const TyreForce& force, double grip, const PeakSlip& peak, double reference) -> double
  {
    const double magnitude = std::hypot(force.drive, force.lateral);
    if (magnitude < 1e-12 or grip <= 0.0) { return 0.0; }
    const double used = std::min(1.0, magnitude / grip);
    const double slip = 1.0 - std::cbrt(1.0 - used);
    return slip * (force.drive / magnitude) * peak.ratio * reference;
  }

  // The sliding force of spinning or locked wheels, or of tracks: the slip along and across the heading, each over the
  // slip at which the tyre grips hardest, sets the force's direction, and how far past that peak it slides sets how
  // much of the grip it passes. With no slip to point it, the force takes the direction of the one that would stop
  // the slide.
  auto sliding_force(double ground_speed,
    double wheel_speed,
    double lateral_speed,
    const TyreForce& wanted,
    double grip,
    const PeakSlip& peak,
    const TractionCurve& traction) -> TyreForce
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

  // A body sliding sideways on wheels that still roll: the wheels' small inertia balances their torque at once, so they
  // find the slip along the heading at which the sliding tyre passes just the drive asked of it, and the rest of the
  // sliding force acts across. Empty when the drive asks more than the sliding tyre can pass: the wheels spin or lock.
  struct RollingSlide
  {
    TyreForce force;
    double slip_velocity{};// wheel minus ground speed
  };

  auto rolling_slide(double lateral_speed,
    double reference,
    const TyreForce& wanted,
    double grip,
    const PeakSlip& peak,
    const TractionCurve& traction) -> std::optional<RollingSlide>
  {
    const double request = wanted.drive;
    const double across = -lateral_speed / (reference * std::tan(peak.angle));
    if (std::abs(across) < 1e-9) {
      // No sideways slip yet to point the force: the drive takes what it asks, the rest goes where the slide is wanted.
      if (std::abs(request) >= grip) { return std::nullopt; }
      const double lateral = std::copysign(std::sqrt(grip * grip - request * request), wanted.lateral);
      return RollingSlide{ .force = { .drive = request, .lateral = lateral }, .slip_velocity = 0.0 };
    }
    // Force along the heading at a slip `along` (a fraction of the peak slip) on top of the slip across.
    const auto along_force = [&](double along) {
      const double slip = std::hypot(along, across);
      return sliding_fraction_at(slip, traction) * grip * along / slip;
    };
    // The force along rises with the slip along to a most, then falls toward the sliding grip: find the most.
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

  // Drive a speed-driven track passes while gripping: the ground speed it reaches in the step falls short of the track
  // speed by the slip that drive needs. Empty when no drive within the grip can satisfy that.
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

  // Torque-driven wheels turn ahead of or behind the ground by the slip their force needs while they grip, or roll at
  // the slip a sideways slide balances them at. Torque the tyre cannot pass spins them up past the peak slip, or down
  // to a lock, until the tyre's drag brings them back under it and they roll again.
  void update_wheel_speed(ContactState& state,
    double previous_slip,
    bool grips,
    std::optional<double> rolling_slip,
    const TyreForce& passed,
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
    // A slide under way that the tyre's drag has carried back through zero slip is over.
    const bool reversed = state.wheels_slipping and previous_slip * slip < 0.0;
    const bool past_peak = std::abs(slip) > peak.ratio * slip_reference(ground_speed, state.wheel_speed);
    const bool spinning_further = std::abs(slip) > std::abs(previous_slip);
    state.wheels_slipping = not reversed and (past_peak or spinning_further);
    if (not state.wheels_slipping) { grip_again(); }
  }

  // Friction stops a slip; it never drives it the other way within a step.
  auto at_most(double force, double wanted) -> double { return std::clamp(force, std::min(0.0, wanted), std::max(0.0, wanted)); }

  // The tyres turn the body's velocity with their cornering force, which a side slope's pull (`lateral_gravity`,
  // positive to the left) adds to: turning down the slope they need less than the turn, turning up it more.
  auto steered_yaw_rate(const ContactInput& input, double grip, double speed, double lateral_gravity) -> double
  {
    if (not input.steered) { return input.yaw_rate; }
    const double drive = std::clamp(input.drive, -grip, grip);
    const double cornering = std::sqrt(std::max(0.0, grip * grip - drive * drive));
    const double moving = std::max(speed, 1e-6);
    const double fastest_right = (lateral_gravity - cornering) / moving;
    const double fastest_left = (lateral_gravity + cornering) / moving;
    // A turn the slope alone pulls harder than: the tyres hold back what they can, and the body slides.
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
  // Everything but the tyre force.
  const Eigen::Vector3d other = gravity_in_plane - rolling * frame.forward + drag;

  const double ground_speed = velocity.dot(frame.forward);
  const double lateral_speed = velocity.dot(frame.left);
  const auto peak = peak_slip(traction, body.traction_coefficient);
  const bool tracks = input.forward_speed.has_value();
  if (tracks) { state.wheel_speed = *input.forward_speed; }
  const double previous_slip = state.wheel_speed - ground_speed;
  // The lateral force that would leave no slip across the heading at the end of the step.
  const double wanted_lateral = -lateral_speed / dt - other.dot(frame.left);

  bool grips = false;
  TyreForce wanted{ .drive = input.drive, .lateral = wanted_lateral };
  if (tracks) {
    const auto track_drive =
      gripping_track_drive(ground_speed, state.wheel_speed, other.dot(frame.forward), wanted_lateral, grip, peak, dt);
    grips = track_drive.has_value();
    wanted.drive = track_drive.value_or((state.wheel_speed - ground_speed) / dt - other.dot(frame.forward));
  } else {
    grips = not state.wheels_slipping and std::hypot(wanted.drive, wanted.lateral) <= grip;
  }

  TyreForce tyre = wanted;
  std::optional<double> rolling_slip;
  if (not grips) {
    const auto rolling = tracks or state.wheels_slipping
                           ? std::nullopt
                           : rolling_slide(lateral_speed, slip_reference(ground_speed, ground_speed), wanted, grip, peak, traction);
    if (rolling) {
      tyre = rolling->force;
      rolling_slip = rolling->slip_velocity;
    } else {
      tyre = sliding_force(ground_speed, state.wheel_speed, lateral_speed, wanted, grip, peak, traction);
    }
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
  if (not tracks) {
    update_wheel_speed(
      state, previous_slip, grips, rolling_slip, tyre, input.drive - drive, grip, peak, traction, max_speed, terrain, dt);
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
