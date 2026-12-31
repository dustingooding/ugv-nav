#include "sim/wheeled_body.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include <Eigen/Geometry>

#include "sim/surface_contact.hpp"

namespace sim {

using control::air_density;
using control::standard_gravity;
using control::Terrain;
using control::VehicleBody;
using control::VehicleState;

namespace {
  using Vector2 = Eigen::Vector2d;

  // Rolling resistance increases from zero to its full value over this speed. This keeps the dynamics smooth at rest.
  constexpr double rolling_onset_speed = 0.1;

  const Eigen::Vector3d gravity{ 0.0, 0.0, -standard_gravity };

  // The vector turned a quarter turn to the left: z × v.
  auto left_of(const Vector2& vector) -> Vector2 { return { -vector.y(), vector.x() }; }

  // The z component of a × b.
  auto cross(const Vector2& a, const Vector2& b) -> double { return a.x() * b.y() - a.y() * b.x(); }

  auto rotation(double angle) -> Eigen::Matrix2d { return Eigen::Rotation2Dd{ angle }.toRotationMatrix(); }

  auto tangential(const Eigen::Vector3d& vector, const Eigen::Vector3d& normal) -> Eigen::Vector3d
  {
    return vector - vector.dot(normal) * normal;
  }

  auto frame_at(const WheeledBodyState& state, const Terrain& terrain) -> ContactFrame
  {
    return contact_frame(terrain, state.position.x(), state.position.y(), state.yaw);
  }

  // A force and its moment about the center of mass, in the axes of base_link at the start of the step.
  struct Load
  {
    Vector2 force{ Vector2::Zero() };
    double moment{};

    void add(const Vector2& at, const Vector2& applied)
    {
      force += applied;
      moment += cross(at, applied);
    }
  };

  // One contact at the start of the step, in the axes of base_link.
  struct Contact
  {
    Vector2 offset;// from the center of mass
    Vector2 along;// the wheel heading
    Vector2 across;// left of the wheel heading
    double lever{};// moment about the center of mass of a unit force across the wheel
    double ground_speed{};// along the heading
    double lateral_speed{};// across the heading
    double torque{};
    std::optional<double> held_speed;
    std::optional<MotorLimits> motor;
    std::optional<double> motor_drive;// the limit force of a motor that cannot hold the held speed
    double grip{};
    PeakSlip peak;
    double rolling{};// rolling resistance force

    [[nodiscard]] auto force(const TireForce& tire) const -> Vector2 { return tire.drive * along + tire.lateral * across; }

    // A speed-held contact whose motor holds its speed.
    [[nodiscard]] auto held() const -> bool { return held_speed and not motor_drive; }

    // The drive that does not come from the solve: the torque of a wheel, or the limit force of the motor of a
    // speed-held contact.
    [[nodiscard]] auto fixed_drive() const -> std::optional<double>
    {
      if (not held_speed) { return torque; }
      return motor_drive;
    }
  };

  // The motion of the center of mass at the start of the step: its velocity and the yaw rate.
  struct Motion
  {
    Vector2 velocity;
    double yaw_rate{};
  };

  // The slip velocity of a gripping speed-held contact on its brush curve, for one component of its force (along or
  // across its heading), and the slope of that slip over the component. `scale` is the slip velocity at the peak.
  struct HeldSlip
  {
    double slip{};
    double slope{};
  };

  auto held_slip(const TireForce& force, double component, double grip, double scale) -> HeldSlip
  {
    constexpr double no_grip_slope = 1e9;
    if (grip <= 0.0) { return { .slip = 0.0, .slope = no_grip_slope }; }
    const double light_slope = scale / (3.0 * grip);
    const double magnitude = std::hypot(force.drive, force.lateral);
    if (magnitude < 1e-9 * grip) { return { .slip = light_slope * component, .slope = light_slope }; }
    constexpr double nearly_all = 1.0 - 1e-6;
    const double used = std::min(magnitude / grip, nearly_all);
    const double share = component / magnitude;
    const double fraction = 1.0 - std::cbrt(1.0 - used);// of the peak slip
    const double secant = fraction * scale / (used * grip);
    const double tangent = light_slope * std::pow(1.0 - used, -2.0 / 3.0);
    return { .slip = fraction * scale * share, .slope = tangent * share * share + secant * (1.0 - share * share) };
  }

  // One unknown force of the gripping solve, along or across the heading of a gripping contact. Each one also is the
  // constraint on the velocity of its contact in its direction.
  struct Constraint
  {
    std::size_t gripping_index{};
    bool along{};
    Vector2 direction;
    double lever{};// moment about the center of mass of a unit force in `direction`
    // The square root of the grip of the contact. Wheel constraints that are the same share their force by grip.
    double weight{};
    double speed{};// the velocity of the contact in `direction` that the constraint asks for, before slip
    // The slip velocity at the peak of a speed-held contact. Zero for a wheel, which has no slip in the solve.
    double peak_slip{};
  };

  auto gripping_constraints(std::span<const Contact> contacts, std::span<const std::size_t> gripping)
    -> std::vector<Constraint>
  {
    std::vector<Constraint> constraints;
    for (std::size_t k = 0; k < gripping.size(); ++k) {
      const auto& contact = contacts[gripping[k]];
      constexpr double least_grip = 1e-9;
      const double weight = std::sqrt(std::max(contact.grip, 0.0) + least_grip);
      // The ground under a speed-held contact shears in proportion to the distance that the contact moves over it.
      const double across_slip =
        contact.held_speed ? std::tan(contact.peak.angle) * std::abs(contact.ground_speed) : 0.0;
      constraints.push_back({ .gripping_index = k,
        .along = false,
        .direction = contact.across,
        .lever = contact.lever,
        .weight = weight,
        .speed = 0.0,
        .peak_slip = across_slip });
      if (contact.held()) {
        constraints.push_back({ .gripping_index = k,
          .along = true,
          .direction = contact.along,
          .lever = cross(contact.offset, contact.along),
          .weight = weight,
          .speed = *contact.held_speed,
          .peak_slip = contact.peak.ratio * std::max(std::abs(*contact.held_speed), std::abs(contact.ground_speed)) });
      }
    }
    return constraints;
  }

  // The forces of the gripping contacts at the end of the step, for each entry of `gripping`, and how far each contact
  // misses its constraints [m/s].
  struct GrippingForces
  {
    std::vector<TireForce> forces;
    std::vector<double> miss;
  };

  // - Across the heading of a wheel: the force that leaves the contact no velocity across.
  // - Along the heading of a speed-held contact: the drive that moves the contact at the held speed, less the slip that
  //   the drive needs. Across it: the force that leaves the contact the slip angle that this force needs. The ground
  //   under a contact shears in proportion to the distance that the contact moves over it, so both slips are fractions
  //   of the held or ground speed. A speed-held contact at rest grips with no slip until it slides.
  // Newton steps on the brush curves find the slips. A step that takes a speed-held contact past its grip falls back
  // inside it. A speed-held contact that needs more than its peak slip misses its constraint. `load` is all other force
  // on the body. The headings at the end of the step turn with the body, by the new yaw rate. The same steps find that
  // turn. Torque-driven wheels pass their torque.
  auto gripping_forces(std::span<const Contact> contacts,
    std::span<const std::size_t> gripping,
    const Motion& now,
    const Load& load,
    double yaw_radius_squared,
    double dt) -> GrippingForces
  {
    const auto constraints = gripping_constraints(contacts, gripping);
    const auto count = static_cast<Eigen::Index>(constraints.size());
    const Vector2 free_velocity = now.velocity + dt * load.force;
    const double free_yaw_rate = now.yaw_rate + dt * load.moment / yaw_radius_squared;
    GrippingForces result{ .forces = std::vector<TireForce>(gripping.size()), .miss = std::vector<double>(gripping.size()) };
    auto& forces = result.forces;
    for (std::size_t k = 0; k < gripping.size(); ++k) {
      if (const auto drive = contacts[gripping[k]].fixed_drive()) { forces[k].drive = *drive; }
    }
    const auto component = [&](const Constraint& row, const std::vector<TireForce>& at) {
      return row.along ? at[row.gripping_index].drive : at[row.gripping_index].lateral;
    };
    const auto slip_of = [&](const Constraint& row, const std::vector<TireForce>& at) {
      if (row.peak_slip <= 0.0) { return HeldSlip{}; }
      const auto& contact = contacts[gripping[row.gripping_index]];
      return held_slip(at[row.gripping_index], component(row, at), contact.grip, row.peak_slip);
    };
    double turn = free_yaw_rate * dt;
    Eigen::MatrixXd response(count, count);// velocity change of each constraint per unit force, over dt
    Eigen::VectorXd free(count);// velocity of each constraint with no gripping force
    constexpr int iterations = 30;
    for (int iteration = 0; iteration < iterations; ++iteration) {
      const Eigen::Matrix2d back = rotation(-turn);
      Eigen::MatrixXd coupling(count, count);
      Eigen::VectorXd change(count);
      for (Eigen::Index i = 0; i < count; ++i) {
        const auto& row = constraints[static_cast<std::size_t>(i)];
        free(i) = (back * free_velocity).dot(row.direction) + free_yaw_rate * row.lever;
        for (Eigen::Index j = 0; j < count; ++j) {
          const auto& column = constraints[static_cast<std::size_t>(j)];
          response(i, j) =
            (back * column.direction).dot(row.direction) + row.lever * column.lever / yaw_radius_squared;
          coupling(i, j) = response(i, j) * column.weight;
        }
        // The slip, linear about the present force: slip ≈ s₀ + s′ · (F − F₀).
        const auto slip = slip_of(row, forces);
        coupling(i, i) += slip.slope / dt * row.weight;
        change(i) = (row.speed - slip.slip + slip.slope * component(row, forces) - free(i)) / dt;
      }
      const Eigen::VectorXd scaled = coupling.completeOrthogonalDecomposition().solve(change);
      auto next = forces;
      double moment = 0.0;
      for (Eigen::Index j = 0; j < count; ++j) {
        const auto& column = constraints[static_cast<std::size_t>(j)];
        const double force = scaled(j) * column.weight;
        (column.along ? next[column.gripping_index].drive : next[column.gripping_index].lateral) = force;
        moment += force * column.lever;
      }
      // A Newton step that takes a speed-held contact past its grip falls back toward the last force, where the brush
      // curve holds.
      for (std::size_t k = 0; k < forces.size(); ++k) {
        const auto& contact = contacts[gripping[k]];
        if (not contact.held_speed) { continue; }
        constexpr double inside = 1.0 - 1e-6;
        constexpr int halvings = 40;
        for (int halving = 0; halving < halvings and std::hypot(next[k].drive, next[k].lateral) > inside * contact.grip;
             ++halving) {
          next[k].drive = 0.5 * (next[k].drive + forces[k].drive);
          next[k].lateral = 0.5 * (next[k].lateral + forces[k].lateral);
        }
      }
      moment = 0.0;
      for (Eigen::Index j = 0; j < count; ++j) {
        const auto& column = constraints[static_cast<std::size_t>(j)];
        moment += component(column, next) * column.lever;
      }
      const double next_turn = (free_yaw_rate + dt * moment / yaw_radius_squared) * dt;
      double moved = 0.0;
      for (std::size_t k = 0; k < forces.size(); ++k) {
        moved = std::max({ moved, std::abs(next[k].drive - forces[k].drive), std::abs(next[k].lateral - forces[k].lateral) });
      }
      const bool settled = std::abs(next_turn - turn) < 1e-15 and moved < 1e-10;
      forces = next;
      turn = next_turn;
      if (settled) { break; }
    }
    // How far each speed-held contact misses the velocity that its slip asks for.
    Eigen::VectorXd applied(count);
    for (Eigen::Index j = 0; j < count; ++j) { applied(j) = component(constraints[static_cast<std::size_t>(j)], forces); }
    const Eigen::VectorXd reached = free + dt * response * applied;
    for (Eigen::Index i = 0; i < count; ++i) {
      const auto& row = constraints[static_cast<std::size_t>(i)];
      if (row.peak_slip <= 0.0) { continue; }
      auto& miss = result.miss[row.gripping_index];
      miss = std::max(miss, std::abs(reached(i) + slip_of(row, forces).slip - row.speed));
    }
    return result;
  }

  // The fraction of its grip that a tire force uses. A tire with no grip cannot pass any force.
  auto grip_used(const TireForce& force, double grip) -> double
  {
    const double magnitude = std::hypot(force.drive, force.lateral);
    if (grip <= 0.0) { return magnitude > 0.0 ? std::numeric_limits<double>::infinity() : 0.0; }
    return magnitude / grip;
  }

  // The tire force on all contacts that slide, and the torque of the wheels that grip, as one load on the body.
  auto total_load(const Load& other,
    std::span<const Contact> contacts,
    std::span<const TireForce> tires,
    const std::vector<bool>& constrained) -> Load
  {
    Load load = other;
    for (std::size_t i = 0; i < contacts.size(); ++i) {
      const auto& wheel = contacts[i];
      const TireForce tire =
        constrained[i] ? TireForce{ .drive = wheel.fixed_drive().value_or(0.0), .lateral = 0.0 } : tires[i];
      load.add(wheel.offset, wheel.force(tire));
    }
    return load;
  }

  // What the tire of a sliding wheel passes:
  // - a wheel that still rolls passes its torque, at the slip that balances it, and the rest of the sliding force across
  // - a wheel that spins or locks, and a speed-held contact, pass the force of their slip.
  // The force does not reverse the slip past `wanted`, the force with which the contact grips.
  struct SlidingTire
  {
    TireForce force;
    std::optional<double> rolling_slip;
  };

  auto sliding_tire(const Contact& wheel, const WheelState& state, const TireForce& wanted, const TractionCurve& traction)
    -> SlidingTire
  {
    SlidingTire result;
    if (wheel.held_speed) {
      result.force = sliding_force(
        wheel.ground_speed, *wheel.held_speed, wheel.lateral_speed, wanted, wheel.grip, wheel.peak, traction);
      if (wheel.motor) { result.force.drive = std::clamp(result.force.drive, -wheel.motor->backward, wheel.motor->forward); }
      return result;
    }
    const auto rolling = state.slipping ? std::nullopt
                                        : rolling_slide(wheel.lateral_speed,
                                            slip_reference(wheel.ground_speed, wheel.ground_speed),
                                            wanted,
                                            wheel.grip,
                                            wheel.peak,
                                            traction);
    if (rolling) {
      result = { .force = rolling->force, .rolling_slip = rolling->slip_velocity };
    } else {
      result.force =
        sliding_force(wheel.ground_speed, state.speed, wheel.lateral_speed, wanted, wheel.grip, wheel.peak, traction);
    }
    result.force.lateral = at_most(result.force.lateral, wanted.lateral);
    return result;
  }

  // A speed-held contact runs at its speed. It spins or locks when it slides with a slip along it past the peak slip.
  auto held_state(double held_speed, double ground_speed, bool grips, const PeakSlip& peak) -> WheelState
  {
    const double reference = slip_reference(ground_speed, held_speed);
    return { .speed = held_speed,
      .slipping = not grips and std::abs(held_speed - ground_speed) > peak.ratio * reference };
  }

  // A speed-held contact whose motor is at its limit runs at the slip of the limit force, or at the ground speed while
  // it slides.
  auto limited_held_state(const Contact& contact, const TireForce& force, double ground_speed, bool grips) -> WheelState
  {
    if (not grips) { return { .speed = ground_speed, .slipping = false }; }
    const double scale = contact.peak.ratio * std::abs(ground_speed);
    return { .speed = ground_speed + held_slip(force, force.drive, contact.grip, scale).slip, .slipping = false };
  }

  // A braked wheel at rest is a speed-held contact at speed 0, with the brake as its motor: the brake applies only the
  // force that holds the wheel, up to the brake force. A wheel at rest is one that is not slipping, with no wheel speed
  // and a ground speed that the brake stops in one step.
  void hold_with_brake(Contact& wheel, const WheelState& state, TravelDirection direction, double dt)
  {
    const double brake = -sign_of(direction) * wheel.torque;
    const double wheel_speed = sign_of(direction) * state.speed;
    if (wheel.held_speed or brake <= 0.0 or state.slipping or wheel_speed > 0.0) { return; }
    if (std::abs(wheel.ground_speed) > brake * dt) { return; }
    wheel.held_speed = 0.0;
    wheel.motor = MotorLimits{ .forward = brake, .backward = brake };
  }

  // The motor of a speed-held contact that cannot apply the force that holds its speed applies its limit. A motor on
  // ground with less grip than its limit always can: the contact slides first, with less force than the grip. Returns
  // true when a motor reached its limit.
  auto limit_held_motors(std::vector<Contact>& contacts, std::span<const TireForce> wanted) -> bool
  {
    bool limited = false;
    for (std::size_t i = 0; i < contacts.size(); ++i) {
      auto& contact = contacts[i];
      if (not contact.held() or not contact.motor) { continue; }
      const double drive = wanted[i].drive;
      if (drive > contact.motor->forward and contact.motor->forward < contact.grip) {
        contact.motor_drive = contact.motor->forward;
        limited = true;
      } else if (drive < -contact.motor->backward and contact.motor->backward < contact.grip) {
        contact.motor_drive = -contact.motor->backward;
        limited = true;
      }
    }
    return limited;
  }

  auto contact_mode(const WheelState& wheel, double ground_speed, TravelDirection direction, bool grips) -> ContactMode
  {
    const double slip = sign_of(direction) * (wheel.speed - ground_speed);
    if (wheel.slipping) { return slip > 0.0 ? ContactMode::spins : ContactMode::locks; }
    return grips ? ContactMode::grips : ContactMode::slides;
  }
}// namespace

auto make_wheeled_body_state(const Terrain& terrain, const VehicleState& pose, std::size_t wheel_count)
  -> WheeledBodyState
{
  const auto frame = contact_frame(terrain, pose.x, pose.y, pose.yaw);
  return { .position = { pose.x, pose.y, terrain.height(pose.x, pose.y) },
    .velocity = pose.speed * frame.forward,
    .yaw = pose.yaw,
    .yaw_rate = 0.0,
    .wheels = std::vector<WheelState>(wheel_count, WheelState{ .speed = pose.speed, .slipping = false }) };
}

auto forward_speed(const WheeledBodyState& state, const Terrain& terrain) -> double
{
  return state.velocity.dot(frame_at(state, terrain).forward);
}

auto lateral_slip(const WheeledBodyState& state, const Terrain& terrain) -> double
{
  return state.velocity.dot(frame_at(state, terrain).left);
}

auto to_pose(const WheeledBodyState& state, const Terrain& terrain) -> VehicleState
{
  return { .x = state.position.x(),
    .y = state.position.y(),
    .yaw = state.yaw,
    .speed = forward_speed(state, terrain) };
}

auto step_wheeled_body(WheeledBodyState& state,
  std::span<const WheelInput> wheels,
  const BodyGeometry& geometry,
  const Terrain& terrain,
  const VehicleBody& body,
  const TractionCurve& traction,
  const TravelLimits& travel,
  double dt) -> WheeledBodyStep
{
  const auto frame = frame_at(state, terrain);
  const double normal_gravity = -gravity.dot(frame.normal);
  const Eigen::Vector3d gravity_in_plane = tangential(gravity, frame.normal);
  const Vector2 planar_gravity{ gravity_in_plane.dot(frame.forward), gravity_in_plane.dot(frame.left) };
  const Vector2 base_velocity{ state.velocity.dot(frame.forward), state.velocity.dot(frame.left) };
  const Vector2& center = geometry.center_of_mass;
  const double radius_squared = geometry.yaw_radius_squared;
  const Motion now{ .velocity = base_velocity + state.yaw_rate * left_of(center), .yaw_rate = state.yaw_rate };

  // Gravity, drag and rolling resistance.
  Load other;
  other.add(Vector2::Zero(), planar_gravity);
  other.add(Vector2::Zero(), -0.5 * air_density * body.drag_area * now.velocity.norm() * now.velocity / body.mass);
  std::vector<Contact> contacts;
  contacts.reserve(wheels.size());
  for (std::size_t index = 0; index < wheels.size(); ++index) {
    const auto& wheel = wheels[index];
    Contact contact;
    contact.offset = wheel.position - center;
    contact.along = { std::cos(wheel.steer), std::sin(wheel.steer) };
    contact.across = left_of(contact.along);
    contact.lever = cross(contact.offset, contact.across);
    const Vector2 velocity = now.velocity + now.yaw_rate * left_of(contact.offset);
    contact.ground_speed = velocity.dot(contact.along);
    contact.lateral_speed = velocity.dot(contact.across);
    contact.torque = wheel.torque;
    contact.held_speed = wheel.held_speed;
    contact.motor = wheel.motor;
    contact.grip = wheel.traction_coefficient * wheel.load;
    contact.peak = peak_slip(traction, wheel.traction_coefficient);
    contact.rolling =
      wheel.rolling_resistance * wheel.load * std::tanh(contact.ground_speed / rolling_onset_speed);
    other.add(contact.offset, -contact.rolling * contact.along);
    hold_with_brake(contact, state.wheels[index], travel.direction, dt);
    contacts.push_back(contact);
  }

  const auto count = contacts.size();
  std::vector<TireForce> tires(count);
  std::vector<std::optional<double>> rolling_slips(count);
  std::vector<bool> grips(count, false);

  // The force that each contact needs if all of them grip. A sliding wheel cannot reverse its slip past this.
  std::vector<std::size_t> gripping(count);
  for (std::size_t i = 0; i < count; ++i) { gripping[i] = i; }
  const auto all_gripping = [&] {
    return gripping_forces(
      contacts, gripping, now, total_load(other, contacts, tires, std::vector<bool>(count, true)), radius_squared, dt)
      .forces;
  };
  auto wanted = all_gripping();
  while (limit_held_motors(contacts, wanted)) { wanted = all_gripping(); }

  // Wheels that spin or lock slide from the start. A speed-held contact holds its speed, so it can grip again at once.
  std::vector<bool> constrained(count, true);
  const auto slips_from_start = [&](std::size_t i) { return state.wheels[i].slipping and not contacts[i].held_speed; };
  std::erase_if(gripping, slips_from_start);
  for (std::size_t i = 0; i < count; ++i) {
    if (not slips_from_start(i)) { continue; }
    constrained[i] = false;
    tires[i] = sliding_tire(contacts[i], state.wheels[i], wanted[i], traction).force;
  }

  // The contact that needs the most of its grip, past its grip, slides. The others grip with its force as a load.
  while (not gripping.empty()) {
    const auto [forces, miss] = gripping_forces(
      contacts, gripping, now, total_load(other, contacts, tires, constrained), radius_squared, dt);
    std::size_t worst = 0;
    double worst_used = 0.0;
    for (std::size_t k = 0; k < gripping.size(); ++k) {
      // A speed-held contact that cannot reach its speed within its peak slip is past its grip.
      constexpr double reached = 1e-6;// [m/s]
      const double used = std::max(grip_used(forces[k], contacts[gripping[k]].grip), miss[k] > reached ? 1.0 + miss[k] : 0.0);
      if (used > worst_used) {
        worst_used = used;
        worst = k;
      }
    }
    if (worst_used <= 1.0) {
      for (std::size_t k = 0; k < gripping.size(); ++k) {
        tires[gripping[k]] = forces[k];
        grips[gripping[k]] = true;
      }
      break;
    }
    const auto i = gripping[worst];
    const auto sliding = sliding_tire(contacts[i], state.wheels[i], forces[worst], traction);
    tires[i] = sliding.force;
    rolling_slips[i] = sliding.rolling_slip;
    constrained[i] = false;
    gripping.erase(gripping.begin() + static_cast<std::ptrdiff_t>(worst));
  }

  // Integrate the body. The velocities after the step are in the axes of base_link after its turn.
  Load load = other;
  for (std::size_t i = 0; i < count; ++i) { load.add(contacts[i].offset, contacts[i].force(tires[i])); }
  const Vector2 center_velocity = now.velocity + dt * load.force;
  double yaw_rate = now.yaw_rate + dt * load.moment / radius_squared;
  Eigen::Matrix2d turned = rotation(yaw_rate * dt);
  Vector2 new_center_velocity = turned.transpose() * center_velocity;
  Vector2 new_base_velocity = new_center_velocity - yaw_rate * left_of(center);
  // Only the way of the gear, within the top speed. The brakes or the drive hold the body where it would roll against
  // the gear. With all wheels gripping, nothing else can move then: the body is at rest.
  const bool held = sign_of(travel.direction) * new_base_velocity.x() < 0.0;
  if (held and std::ranges::all_of(grips, [](bool grip) { return grip; })) {
    yaw_rate = 0.0;
    turned = Eigen::Matrix2d::Identity();
    new_center_velocity = Vector2::Zero();
    new_base_velocity = Vector2::Zero();
  }
  const double forward_change = travel.speeds().nearest_to(new_base_velocity.x()) - new_base_velocity.x();
  new_base_velocity.x() += forward_change;
  new_center_velocity.x() += forward_change;
  const double turn = yaw_rate * dt;

  const Vector2 delivered = (new_center_velocity - turned.transpose() * now.velocity) / dt;
  const double yaw_acceleration = (yaw_rate - now.yaw_rate) / dt;
  const Vector2 imu_offset = geometry.imu - center;
  const Vector2 imu_acceleration =
    delivered + yaw_acceleration * left_of(imu_offset) - yaw_rate * yaw_rate * imu_offset;

  // The center of mass moves with its velocity, and base_link turns about it.
  const Vector2 displacement = dt * (turned * new_center_velocity) + (center - turned * center);
  state.position += displacement.x() * frame.forward + displacement.y() * frame.left;
  state.position.z() = terrain.height(state.position.x(), state.position.y());
  state.yaw += turn;
  state.yaw_rate = yaw_rate;
  const auto new_frame = frame_at(state, terrain);
  state.velocity = new_base_velocity.x() * new_frame.forward + new_base_velocity.y() * new_frame.left;

  WheeledBodyStep result;
  result.tire_forces = tires;
  for (std::size_t i = 0; i < count; ++i) {
    const auto& wheel = contacts[i];
    const double ground_speed = (new_center_velocity + yaw_rate * left_of(wheel.offset)).dot(wheel.along);
    if (wheel.motor_drive) {
      state.wheels[i] = limited_held_state(wheel, tires[i], ground_speed, grips[i]);
    } else if (wheel.held_speed) {
      state.wheels[i] = held_state(*wheel.held_speed, ground_speed, grips[i], wheel.peak);
    } else {
      update_wheel_speed(state.wheels[i],
      { .ground_speed = ground_speed,
        .previous_slip = state.wheels[i].speed - wheel.ground_speed,
        .grips = grips[i],
        .rolling_slip = rolling_slips[i],
        .passed = tires[i],
        .unpassed_drive = wheel.torque - tires[i].drive,
        .grip = wheel.grip,
        .peak = wheel.peak,
        .inertia_ratio = wheels[i].inertia_ratio,
        .speeds = travel.speeds() },
      dt);
    }
    result.contact_modes.push_back(contact_mode(state.wheels[i], ground_speed, travel.direction, grips[i]));
    result.drive += tires[i].drive;
    result.longitudinal_force += wheel.force(tires[i]).x() - wheel.rolling * wheel.along.x();
    result.lateral_force += wheel.force(tires[i]).y() - wheel.rolling * wheel.along.y();
  }
  result.net_acceleration = (new_base_velocity.x() - base_velocity.x()) / dt;
  result.imu = { .longitudinal_acceleration = imu_acceleration.x(),
    .lateral_acceleration = imu_acceleration.y(),
    .yaw_rate = yaw_rate,
    .longitudinal_gravity = (turned.transpose() * planar_gravity).x(),
    .lateral_gravity = (turned.transpose() * planar_gravity).y(),
    .normal_gravity = normal_gravity };
  return result;
}

}// namespace sim
