#include "control/wheeled_body.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include <Eigen/Geometry>

#include "control/surface_contact.hpp"

namespace control {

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

  // One wheel at the start of the step, in the axes of base_link.
  struct Contact
  {
    Vector2 offset;// from the center of mass
    Vector2 along;// the wheel heading
    Vector2 across;// left of the wheel heading
    double lever{};// moment about the center of mass of a unit force across the wheel
    double ground_speed{};// along the heading
    double lateral_speed{};// across the heading
    double torque{};
    double grip{};
    PeakSlip peak;
    double rolling{};// rolling resistance force

    [[nodiscard]] auto force(const TireForce& tire) const -> Vector2 { return tire.drive * along + tire.lateral * across; }
  };

  // The motion of the center of mass at the start of the step: its velocity and the yaw rate.
  struct Motion
  {
    Vector2 velocity;
    double yaw_rate{};
  };

  // The lateral forces of the gripping wheels that leave each of their contacts no velocity across the wheel heading at
  // the end of the step. `load` is all other force on the body. The wheel headings at the end of the step turn with the
  // body, by the new yaw rate. A few fixed-point steps find that turn.
  auto gripping_lateral_forces(std::span<const Contact> contacts,
    std::span<const std::size_t> gripping,
    const Motion& now,
    const Load& load,
    double yaw_radius_squared,
    double dt) -> Eigen::VectorXd
  {
    const auto count = static_cast<Eigen::Index>(gripping.size());
    const Vector2 free_velocity = now.velocity + dt * load.force;
    const double free_yaw_rate = now.yaw_rate + dt * load.moment / yaw_radius_squared;
    Eigen::VectorXd lateral = Eigen::VectorXd::Zero(count);
    double turn = free_yaw_rate * dt;
    constexpr int iterations = 20;
    for (int iteration = 0; iteration < iterations; ++iteration) {
      const Eigen::Matrix2d back = rotation(-turn);
      Eigen::MatrixXd coupling(count, count);
      Eigen::VectorXd velocity_across(count);
      for (Eigen::Index i = 0; i < count; ++i) {
        const auto& wheel = contacts[gripping[static_cast<std::size_t>(i)]];
        velocity_across(i) = (back * free_velocity).dot(wheel.across) + free_yaw_rate * wheel.lever;
        for (Eigen::Index j = 0; j < count; ++j) {
          const auto& other = contacts[gripping[static_cast<std::size_t>(j)]];
          coupling(i, j) = (back * other.across).dot(wheel.across) + wheel.lever * other.lever / yaw_radius_squared;
        }
      }
      lateral = coupling.colPivHouseholderQr().solve(-velocity_across / dt);
      double moment = 0.0;
      for (Eigen::Index j = 0; j < count; ++j) { moment += lateral(j) * contacts[gripping[static_cast<std::size_t>(j)]].lever; }
      const double new_turn = (free_yaw_rate + dt * moment / yaw_radius_squared) * dt;
      const bool settled = std::abs(new_turn - turn) < 1e-15;
      turn = new_turn;
      if (settled) { break; }
    }
    return lateral;
  }

  // The fraction of its grip that a tire force uses. A tire with no grip cannot pass any force.
  auto grip_used(const TireForce& force, double grip) -> double
  {
    const double magnitude = std::hypot(force.drive, force.lateral);
    if (grip <= 0.0) { return magnitude > 0.0 ? std::numeric_limits<double>::infinity() : 0.0; }
    return magnitude / grip;
  }

  // The tire force on all wheels that grip or slide, as one load on the body.
  auto total_load(const Load& other,
    std::span<const Contact> contacts,
    std::span<const TireForce> tires,
    const std::vector<bool>& constrained) -> Load
  {
    Load load = other;
    for (std::size_t i = 0; i < contacts.size(); ++i) {
      const auto& wheel = contacts[i];
      const TireForce tire = constrained[i] ? TireForce{ .drive = wheel.torque, .lateral = 0.0 } : tires[i];
      load.add(wheel.offset, wheel.force(tire));
    }
    return load;
  }

  // What the tire of a sliding wheel passes:
  // - a wheel that still rolls passes its torque, at the slip that balances it, and the rest of the sliding force across
  // - a wheel that spins or locks passes the force of its slip.
  struct SlidingTire
  {
    TireForce force;
    std::optional<double> rolling_slip;
  };

  auto sliding_tire(const Contact& wheel, const WheelState& state, double wanted_lateral, const TractionCurve& traction)
    -> SlidingTire
  {
    const TireForce wanted{ .drive = wheel.torque, .lateral = wanted_lateral };
    SlidingTire result;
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
    result.force.lateral = at_most(result.force.lateral, wanted_lateral);
    return result;
  }

  auto contact_mode(const WheelState& wheel, double ground_speed, bool grips) -> ContactMode
  {
    if (wheel.slipping) { return wheel.speed > ground_speed ? ContactMode::spins : ContactMode::locks; }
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
  double max_speed,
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
  for (const auto& wheel : wheels) {
    Contact contact;
    contact.offset = wheel.position - center;
    contact.along = { std::cos(wheel.steer), std::sin(wheel.steer) };
    contact.across = left_of(contact.along);
    contact.lever = cross(contact.offset, contact.across);
    const Vector2 velocity = now.velocity + now.yaw_rate * left_of(contact.offset);
    contact.ground_speed = velocity.dot(contact.along);
    contact.lateral_speed = velocity.dot(contact.across);
    contact.torque = wheel.torque;
    contact.grip = wheel.traction_coefficient * wheel.load;
    contact.peak = peak_slip(traction, wheel.traction_coefficient);
    contact.rolling =
      wheel.rolling_resistance * wheel.load * std::tanh(std::max(0.0, contact.ground_speed) / rolling_onset_speed);
    other.add(contact.offset, -contact.rolling * contact.along);
    contacts.push_back(contact);
  }

  const auto count = contacts.size();
  std::vector<TireForce> tires(count);
  std::vector<std::optional<double>> rolling_slips(count);
  std::vector<bool> grips(count, false);

  // The lateral force that each wheel needs if all of them grip. A sliding wheel cannot reverse its slip past this.
  std::vector<std::size_t> gripping(count);
  for (std::size_t i = 0; i < count; ++i) { gripping[i] = i; }
  const auto all_gripping = gripping_lateral_forces(
    contacts, gripping, now, total_load(other, contacts, tires, std::vector<bool>(count, true)), radius_squared, dt);
  std::vector<double> wanted_lateral(count);
  for (std::size_t i = 0; i < count; ++i) { wanted_lateral[i] = all_gripping(static_cast<Eigen::Index>(i)); }

  // Wheels that spin or lock slide from the start.
  std::vector<bool> constrained(count, true);
  std::erase_if(gripping, [&](std::size_t i) { return state.wheels[i].slipping; });
  for (std::size_t i = 0; i < count; ++i) {
    if (not state.wheels[i].slipping) { continue; }
    constrained[i] = false;
    tires[i] = sliding_tire(contacts[i], state.wheels[i], wanted_lateral[i], traction).force;
  }

  // The wheel that needs the most of its grip, past its grip, slides. The others grip with its force as a load.
  while (not gripping.empty()) {
    const auto lateral = gripping_lateral_forces(
      contacts, gripping, now, total_load(other, contacts, tires, constrained), radius_squared, dt);
    std::size_t worst = 0;
    double worst_used = 0.0;
    for (std::size_t k = 0; k < gripping.size(); ++k) {
      const auto& wheel = contacts[gripping[k]];
      const double used = grip_used({ .drive = wheel.torque, .lateral = lateral(static_cast<Eigen::Index>(k)) }, wheel.grip);
      if (used > worst_used) {
        worst_used = used;
        worst = k;
      }
    }
    if (worst_used <= 1.0) {
      for (std::size_t k = 0; k < gripping.size(); ++k) {
        const auto i = gripping[k];
        tires[i] = { .drive = contacts[i].torque, .lateral = lateral(static_cast<Eigen::Index>(k)) };
        grips[i] = true;
      }
      break;
    }
    const auto i = gripping[worst];
    const auto sliding = sliding_tire(contacts[i], state.wheels[i], lateral(static_cast<Eigen::Index>(worst)), traction);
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
  // Forward only, within the top speed. The brakes or the drive hold the body where it would roll back. With all
  // wheels gripping, nothing else can move then: the body is at rest.
  const bool held = new_base_velocity.x() < 0.0;
  if (held and std::ranges::all_of(grips, [](bool grip) { return grip; })) {
    yaw_rate = 0.0;
    turned = Eigen::Matrix2d::Identity();
    new_center_velocity = Vector2::Zero();
    new_base_velocity = Vector2::Zero();
  }
  const double forward_change = std::clamp(new_base_velocity.x(), 0.0, max_speed) - new_base_velocity.x();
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
        .max_speed = max_speed },
      dt);
    result.contact_modes.push_back(contact_mode(state.wheels[i], ground_speed, grips[i]));
    result.drive += tires[i].drive;
    result.longitudinal_force += wheel.force(tires[i]).x() - wheel.rolling * wheel.along.x();
  }
  result.net_acceleration = (new_base_velocity.x() - base_velocity.x()) / dt;
  result.imu = { .longitudinal_acceleration = imu_acceleration.x(),
    .lateral_acceleration = imu_acceleration.y(),
    .yaw_rate = yaw_rate,
    .lateral_gravity = (turned.transpose() * planar_gravity).y(),
    .normal_gravity = normal_gravity };
  return result;
}

}// namespace control
