#include "sim/mujoco_ackermann_plant.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>

#include "control/tipping.hpp"
#include "sim/surface_contact.hpp"

namespace sim {

using control::power_limited_drive;
using control::split_drive;
using control::standard_gravity;
using control::wheelbase;

namespace {
  constexpr std::array<const char*, wheel_count> wheel_names{ "front_left", "front_right", "rear_left", "rear_right" };
  constexpr const char* truck_name = "truck";
  constexpr const char* rear_axle_name = "rear_axle";
  // The steering holds its angle as a stiff spring at this natural frequency, with critical damping.
  constexpr double steering_frequency = 200.0;// [rad/s]

  struct DeleteSpecification
  {
    void operator()(mjSpec* specification) const { mj_deleteSpec(specification); }
  };

  auto is_front(std::size_t wheel) -> bool { return wheel == front_left or wheel == front_right; }

  auto contact_of(const Axles& axles, std::size_t wheel) -> Eigen::Vector3d
  {
    const std::array contacts{ &axles.front_left, &axles.front_right, &axles.rear_left, &axles.rear_right };
    return contacts.at(wheel)->translation();
  }

  // The inertia about a point at `offset` from the center of a mass.
  auto moved_inertia(double mass, const Eigen::Vector3d& offset) -> Eigen::Matrix3d
  {
    return mass * (offset.squaredNorm() * Eigen::Matrix3d::Identity() - offset * offset.transpose());
  }

  void set_values(double* target, std::initializer_list<double> values) { std::ranges::copy(values, target); }

  void set_vector(double* target, const Eigen::Vector3d& vector) { std::copy_n(vector.data(), 3, target); }

  // A solid cylinder about the y axis.
  auto cylinder_inertia(double mass, double radius, double width) -> Eigen::Vector3d
  {
    const double radius_squared = radius * radius;
    const double across = mass * (3.0 * radius_squared + width * width) / 12.0;
    return { across, 0.5 * mass * radius_squared, across };
  }

  auto wheel_inertia(const SprungWheelParams& wheels) -> Eigen::Vector3d
  {
    return cylinder_inertia(wheels.wheel_mass, wheels.wheel_radius, wheels.tire_width);
  }

  // The housing of a solid axle: as wide as the track, with a radius of about a quarter of that of its wheels.
  auto axle_inertia(const SolidAxleParams& axle, const Axles& axles, const SprungWheelParams& wheels) -> Eigen::Vector3d
  {
    const double track = contact_of(axles, rear_left).y() - contact_of(axles, rear_right).y();
    return cylinder_inertia(axle.mass, 0.25 * wheels.wheel_radius, track);
  }

  auto middle_of_rear_contacts(const Axles& axles) -> Eigen::Vector3d
  {
    return 0.5 * (contact_of(axles, rear_left) + contact_of(axles, rear_right));
  }

  // [kg·m²] of one wheel about its axle, with its share of the drivetrain.
  auto spin_inertia(const AckermannPlantParams& params, const SprungWheelParams& wheels) -> double
  {
    const double rotating_mass = params.tires.wheel_inertia_ratio * params.body.mass / static_cast<double>(wheel_count);
    return std::max(rotating_mass * wheels.wheel_radius * wheels.wheel_radius, wheel_inertia(wheels).y());
  }

  struct SprungBody
  {
    double mass{};
    Eigen::Vector3d center;// in base_link
    Eigen::Matrix3d inertia;// about the center, in the axes of base_link
  };

  // The vehicle without its wheels and without a solid axle.
  auto sprung_body(const AckermannPlantParams& params, const SprungWheelParams& wheels) -> SprungBody
  {
    const auto& chassis = params.chassis;
    const Eigen::Vector3d whole_center = chassis.center_of_mass.translation();
    const Eigen::Matrix3d turn = chassis.center_of_mass.linear();
    SprungBody body{ .mass = params.body.mass,
      .center = params.body.mass * whole_center,
      .inertia = turn * chassis.inertia * turn.transpose() };
    const auto take_off = [&](double mass, const Eigen::Vector3d& contact, const Eigen::Vector3d& principal_inertia) {
      const Eigen::Vector3d place = contact + wheels.wheel_radius * Eigen::Vector3d::UnitZ();
      const Eigen::Matrix3d own_inertia = principal_inertia.asDiagonal();
      body.mass -= mass;
      body.center -= mass * place;
      body.inertia -= own_inertia + moved_inertia(mass, place - whole_center);
    };
    for (std::size_t wheel = 0; wheel < wheel_count; ++wheel) {
      take_off(wheels.wheel_mass, contact_of(params.axles, wheel), wheel_inertia(wheels));
    }
    if (const auto& axle = wheels.solid_rear_axle) {
      take_off(axle->mass, middle_of_rear_contacts(params.axles), axle_inertia(*axle, params.axles, wheels));
    }
    body.center /= body.mass;
    body.inertia -= moved_inertia(body.mass, body.center - whole_center);
    return body;
  }

  // [N/m] The spring of one wheel. In a row with its tire, it gives the body the frequency of the suspension.
  auto spring_rate(const AckermannPlantParams& params, const SprungWheelParams& wheels, double sprung_mass) -> double
  {
    const double natural = 2.0 * std::numbers::pi * params.chassis.suspension.frequency;
    const double together = sprung_mass / static_cast<double>(wheel_count) * natural * natural;
    if (together >= wheels.tire_stiffness) {
      throw std::invalid_argument{ "the tires are too soft for the frequency of the suspension" };
    }
    return together * wheels.tire_stiffness / (wheels.tire_stiffness - together);
  }

  auto add_joint(mjsBody* body, mjtJoint type, const std::string& name, const Eigen::Vector3d& axis) -> mjsJoint*
  {
    auto* joint = mjs_addJoint(body, nullptr);
    mjs_setName(joint->element, name.c_str());
    joint->type = type;
    set_vector(joint->axis, axis);
    return joint;
  }

  // The spring, the damper and the stops of one corner of the vehicle.
  struct Corner
  {
    double rate{};// [N/m]
    double damping{};// [N·s/m]
    double droop{};// [m]
    double bump{};// [m]
  };

  void add_corner(mjsJoint& travel, const Corner& corner, double load_at_rest)
  {
    travel.stiffness[0] = corner.rate;
    travel.springref = -load_at_rest / corner.rate;
    travel.damping[0] = corner.damping;
    travel.limited = mjLIMITED_TRUE;
    set_values(travel.range, { -corner.droop, corner.bump });
  }

  void add_corner(mjsTendon& travel, const Corner& corner, double load_at_rest)
  {
    travel.stiffness[0] = corner.rate;
    std::ranges::fill(travel.springlength, -load_at_rest / corner.rate);
    travel.damping[0] = corner.damping;
    travel.limited = mjLIMITED_TRUE;
    set_values(travel.range, { -corner.droop, corner.bump });
  }

  auto joint_id(const MujocoWorld& world, const std::string& name) -> int
  {
    return mj_name2id(&world.model(), mjOBJ_JOINT, name.c_str());
  }

  auto truck_id(const MujocoWorld& world) -> int { return mj_name2id(&world.model(), mjOBJ_BODY, truck_name); }

  // The turn of the body to the map: its columns are its axes.
  auto attitude(const MujocoWorld& world) -> Eigen::Matrix3d
  {
    return Eigen::Quaterniond{ world.state().qpos[3], world.state().qpos[4], world.state().qpos[5], world.state().qpos[6] }
      .toRotationMatrix();
  }

  void set_pose(MujocoWorld& world, const Eigen::Vector3d& position, const Eigen::Matrix3d& turn)
  {
    auto* coordinates = world.state().qpos;
    set_vector(coordinates, position);
    const Eigen::Quaterniond quaternion{ turn };
    set_values(coordinates + 3, { quaternion.w(), quaternion.x(), quaternion.y(), quaternion.z() });
  }

  auto axes_of(const ContactFrame& frame) -> Eigen::Matrix3d
  {
    Eigen::Matrix3d axes;
    axes << frame.forward, frame.left, frame.normal;
    return axes;
  }

  // The steering angle of a front wheel on the circle that the middle of the axle turns on.
  auto wheel_angle(double steering, const Axles& axles, double left) -> double
  {
    const double base = wheelbase(axles);
    const double tangent = std::tan(steering);
    return std::atan(tangent * base / (base - left * tangent));
  }

  // The speed of a wheel that rolls at `place` in base_link, for each unit of the speed of base_link: a wheel on a wider
  // circle than the middle of the rear axle rolls faster.
  auto rolling_ratio(double steering, const Axles& axles, const Eigen::Vector3d& place) -> double
  {
    const double curvature = std::tan(steering) / wheelbase(axles);
    return std::hypot(1.0 - curvature * place.y(), curvature * place.x());
  }
}// namespace

MujocoAckermannPlant::MujocoAckermannPlant(AckermannPlantParams params,
  const VehicleState& initial_state,
  Terrain terrain,
  SurfaceField surface,
  const SprungWheelParams& wheels)
  : params_{ std::move(params) }, wheels_{ wheels }, terrain_{ std::move(terrain) }, surface_{ std::move(surface) },
    window_{ wheels.ground }, world_{ make_world() }
{
  connect_wheels();
  reset(initial_state);
}

auto MujocoAckermannPlant::make_world() const -> MujocoWorld
{
  const std::unique_ptr<mjSpec, DeleteSpecification> specification{ mj_makeSpec() };
  auto& option = specification->option;
  option.timestep = wheels_.longest_time_step;
  option.integrator = mjINT_IMPLICITFAST;
  option.cone = mjCONE_ELLIPTIC;
  set_values(option.gravity, { 0.0, 0.0, -standard_gravity });
  window_.add_to(*specification);

  if (const auto& axle = wheels_.solid_rear_axle; axle and (axle->mass <= 0.0 or axle->spring_spacing <= 0.0)) {
    throw std::invalid_argument{ "a solid axle needs a mass and a distance between its springs" };
  }
  const auto sprung = sprung_body(params_, wheels_);
  auto* truck = mjs_addBody(mjs_findBody(specification.get(), "world"), nullptr);
  mjs_setName(truck->element, truck_name);
  mjs_addFreeJoint(truck);
  truck->explicitinertial = 1;
  truck->mass = sprung.mass;
  set_vector(truck->ipos, sprung.center);
  const auto& inertia = sprung.inertia;
  set_values(truck->fullinertia,
    { inertia(0, 0), inertia(1, 1), inertia(2, 2), inertia(0, 1), inertia(0, 2), inertia(1, 2) });

  const auto [rearmost, foremost] =
    std::ranges::minmax(params_.chassis.outline, {}, [](const Eigen::Vector2d& corner) { return corner.x(); });
  auto* shell = mjs_addGeom(truck, nullptr);
  mjs_setName(shell->element, "shell");
  shell->type = mjGEOM_BOX;
  set_values(shell->size,
    { 0.5 * (foremost.x() - rearmost.x()),
      0.5 * wheels_.body_width,
      0.5 * (wheels_.body_height - wheels_.ground_clearance) });
  set_values(shell->pos,
    { 0.5 * (foremost.x() + rearmost.x()), 0.0, 0.5 * (wheels_.body_height + wheels_.ground_clearance) });
  shell->friction[0] = wheels_.body_friction;
  shell->priority = 1;

  const double rate = spring_rate(params_, wheels_, sprung.mass);
  const Corner corner{ .rate = rate,
    .damping = 2.0 * params_.chassis.suspension.damping
               * std::sqrt(rate * sprung.mass / static_cast<double>(wheel_count)),
    .droop = wheels_.droop_travel,
    .bump = wheels_.bump_travel };
  const auto loads = static_loads();
  const auto place_at_rest = [this](std::size_t wheel) -> Eigen::Vector3d {
    return contact_of(params_.axles, wheel) + axle_height(wheel) * Eigen::Vector3d::UnitZ();
  };
  const double wheel_weight = wheels_.wheel_mass * standard_gravity;
  const auto add_body = [](mjsBody* parent, const std::string& name, double mass, const Eigen::Vector3d& own_inertia) {
    auto* body = mjs_addBody(parent, nullptr);
    mjs_setName(body->element, name.c_str());
    body->explicitinertial = 1;
    body->mass = mass;
    // Without a place, MuJoCo puts the center of mass at the position of the body in its parent.
    set_vector(body->ipos, Eigen::Vector3d::Zero());
    set_vector(body->inertia, own_inertia);
    return body;
  };
  const auto add_wheel = [&](mjsBody* parent, std::size_t wheel) {
    return add_body(parent, wheel_names.at(wheel), wheels_.wheel_mass, wheel_inertia(wheels_));
  };
  const auto add_spin = [&](mjsBody* body, std::size_t wheel) {
    auto* spin = add_joint(body, mjJNT_HINGE, std::string{ wheel_names.at(wheel) } + "_spin", Eigen::Vector3d::UnitY());
    spin->armature = spin_inertia(params_, wheels_) - wheel_inertia(wheels_).y();
  };

  const auto add_sprung_wheel = [&](std::size_t wheel) {
    const std::string name{ wheel_names.at(wheel) };
    auto* body = add_wheel(truck, wheel);
    set_vector(body->pos, place_at_rest(wheel));
    // At its place at rest, the spring carries its share of the body.
    auto* travel = add_joint(body, mjJNT_SLIDE, name + "_travel", Eigen::Vector3d::UnitZ());
    add_corner(*travel, corner, loads.at(wheel) - wheel_weight);
    if (is_front(wheel)) {
      auto* steer = add_joint(body, mjJNT_HINGE, name + "_steer", Eigen::Vector3d::UnitZ());
      steer->armature = wheels_.steering_inertia;
      steer->damping[0] = 2.0 * wheels_.steering_inertia * steering_frequency;
    }
    add_spin(body, wheel);
  };

  const auto add_solid_rear_axle = [&](const SolidAxleParams& axle) {
    const Eigen::Vector3d middle = 0.5 * (place_at_rest(rear_left) + place_at_rest(rear_right));
    auto* body = add_body(truck, rear_axle_name, axle.mass, axle_inertia(axle, params_.axles, wheels_));
    set_vector(body->pos, middle);
    const std::string travel_name = std::string{ rear_axle_name } + "_travel";
    const std::string roll_name = std::string{ rear_axle_name } + "_roll";
    add_joint(body, mjJNT_SLIDE, travel_name, Eigen::Vector3d::UnitZ());
    add_joint(body, mjJNT_HINGE, roll_name, Eigen::Vector3d::UnitX());
    double roll_moment = 0.0;// [N·m] of the loads of the wheels about the middle of the axle
    for (const std::size_t wheel : { rear_left, rear_right }) {
      const Eigen::Vector3d place = place_at_rest(wheel) - middle;
      auto* wheel_body = add_wheel(body, wheel);
      set_vector(wheel_body->pos, place);
      add_spin(wheel_body, wheel);
      roll_moment += loads.at(wheel) * place.y();
    }
    // The travel at a spring is the travel of the axle and the part from its roll. This holds for the small roll of an axle.
    const double carried =
      loads.at(rear_left) + loads.at(rear_right) - 2.0 * wheel_weight - axle.mass * standard_gravity;
    for (const double side : { 1.0, -1.0 }) {
      const double left = side * 0.5 * axle.spring_spacing;
      auto* spring = mjs_addTendon(specification.get(), nullptr);
      mjs_wrapJoint(spring, travel_name.c_str(), 1.0);
      mjs_wrapJoint(spring, roll_name.c_str(), left);
      add_corner(*spring, corner, 0.5 * carried + 0.5 * roll_moment / left);
    }
  };

  add_sprung_wheel(front_left);
  add_sprung_wheel(front_right);
  if (wheels_.solid_rear_axle) {
    add_solid_rear_axle(*wheels_.solid_rear_axle);
  } else {
    add_sprung_wheel(rear_left);
    add_sprung_wheel(rear_right);
  }
  return MujocoWorld{ *specification };
}

void MujocoAckermannPlant::connect_wheels()
{
  const MujocoTireParams tire{ .grip = { .traction = params_.tires,
                                 .relaxation_length = wheels_.relaxation_length,
                                 .damping_time = wheels_.tire_damping_time },
    .radius = wheels_.wheel_radius,
    .width = wheels_.tire_width,
    .stiffness = wheels_.tire_stiffness,
    .damping = wheels_.tire_damping };
  tires_.clear();
  for (std::size_t wheel = 0; wheel < wheel_count; ++wheel) {
    const std::string name{ wheel_names.at(wheel) };
    tires_.emplace_back(world_, name, tire);
    joints_.at(wheel) = { .steer = joint_id(world_, name + "_steer"),
      .spin = joint_id(world_, name + "_spin") };
  }
}

// [N] The load of each wheel at rest on level ground, with equal loads on the left and the right of an axle when the
// center of mass is in the middle.
auto MujocoAckermannPlant::static_loads() const -> std::array<double, wheel_count>
{
  const auto axle = axle_loads(params_.chassis, params_.axles, standard_gravity, 0.0);
  const double left_of_middle = params_.chassis.center_of_mass.translation().y();
  std::array<double, wheel_count> loads{};
  for (std::size_t wheel = 0; wheel < wheel_count; ++wheel) {
    const double left = contact_of(params_.axles, wheel).y();
    const double share = 0.5 + 0.5 * left_of_middle / left;
    loads.at(wheel) = params_.body.mass * share * (is_front(wheel) ? axle.front : axle.rear);
  }
  return loads;
}

auto MujocoAckermannPlant::axle_height(std::size_t wheel) const -> double
{
  return wheels_.wheel_radius - static_loads().at(wheel) / wheels_.tire_stiffness;
}

// Puts the truck on the ground at `state`, with each wheel at its place at rest and rolling with the truck.
void MujocoAckermannPlant::place(const VehicleState& state)
{
  window_.sample(world_, terrain_, state.x, state.y);
  mj_resetData(&world_.model(), &world_.state());
  const auto frame = contact_frame(terrain_, state.x, state.y, state.yaw);
  const Eigen::Vector3d position{ state.x, state.y, terrain_.height(state.x, state.y) };
  set_pose(world_, position - window_.origin(), axes_of(frame));
  auto& data = world_.state();
  set_vector(data.qvel, state.speed * frame.forward);
  for (std::size_t wheel = 0; wheel < wheel_count; ++wheel) {
    data.qvel[world_.model().jnt_dofadr[joints_.at(wheel).spin]] = state.speed / axle_height(wheel);
  }
  for (auto& tire : tires_) { tire.reset(); }
}

void MujocoAckermannPlant::reset(const VehicleState& state)
{
  place(state);
  direction_ = moving_direction(state.speed);
  actuators_ = {};
  steering_rate_ = 0.0;
  drive_request_ = 0.0;
  travel_drive_ = 0.0;
  net_acceleration_ = 0.0;
  axle_contact_modes_ = {};
  imu_ = {};
  read_state();
}

void MujocoAckermannPlant::set_params(const AckermannPlantParams& params)
{
  // The new model has the same joints, so the motion goes on in it.
  const std::vector<double> positions{ world_.state().qpos, world_.state().qpos + world_.model().nq };
  const std::vector<double> velocities{ world_.state().qvel, world_.state().qvel + world_.model().nv };
  params_ = params;
  world_ = make_world();
  connect_wheels();
  std::ranges::copy(positions, world_.state().qpos);
  std::ranges::copy(velocities, world_.state().qvel);
  follow_with_window();
}

void MujocoAckermannPlant::set_terrain(Terrain terrain)
{
  if (terrain == terrain_) { return; }
  terrain_ = std::move(terrain);
  place(state_);
  read_state();
}

void MujocoAckermannPlant::extend_terrain(Terrain terrain)
{
  terrain_ = std::move(terrain);
  follow_with_window();
}

// Samples the ground around the truck. The truck keeps its place in the map.
void MujocoAckermannPlant::follow_with_window()
{
  const Eigen::Vector3d before = window_.origin();
  window_.sample(world_, terrain_, state_.x, state_.y);
  Eigen::Map<Eigen::Vector3d>{ world_.state().qpos } += before - window_.origin();
}

void MujocoAckermannPlant::displace(double lateral_offset, double yaw_offset)
{
  place(displaced(state_, lateral_offset, yaw_offset));
  read_state();
}

void MujocoAckermannPlant::step(const DriveCommand& command, double dt)
{
  direction_ = gear_after_request(direction_, command.direction, state_.speed);
  // The motor does not drive against the gear that the driver asks for. The brakes work in each gear.
  const bool in_gear = direction_ == command.direction;
  update_steering(command.turn, dt);
  update_drive_request(in_gear ? command.acceleration : std::min(command.acceleration, 0.0), dt);
  const double sign = sign_of(direction_);
  const double fastest = std::max(sign * state_.speed, sign * wheel_speed());
  travel_drive_ = std::min(drive_request_, power_limited_drive(params_.body, fastest));

  const double speed_before = state_.speed;
  const Eigen::Vector3d imu_velocity_before = body_motion().velocity_of(params_.chassis.imu.translation());
  constexpr double tolerance = 1e-9;
  const int steps = std::max(1, static_cast<int>(std::ceil(dt / wheels_.longest_time_step - tolerance)));
  world_.model().opt.timestep = dt / steps;
  for (int i = 0; i < steps; ++i) {
    world_.step([this](MujocoWorld& world) { apply_forces(world); });
  }
  read_state();
  read_imu(imu_velocity_before, dt);
  read_contact_modes();
  net_acceleration_ = (state_.speed - speed_before) / dt;
  if (window_.needs_to_follow(state_.x, state_.y)) { follow_with_window(); }
  if (sign * state_.speed >= travel_limits(params_.longitudinal, direction_).max_speed) { drive_request_ = std::min(drive_request_, 0.0); }
}

void MujocoAckermannPlant::apply_forces(MujocoWorld& world)
{
  std::array<double, wheel_count> traction{};
  double passed = 0.0;
  for (std::size_t wheel = 0; wheel < wheel_count; ++wheel) {
    const int body = world.model().jnt_bodyid[joints_.at(wheel).spin];
    const double* center = world.state().xpos + 3 * body;
    const auto ground =
      with_surface(params_.body, surface_.at(center[0] + window_.origin().x(), center[1] + window_.origin().y()));
    traction.at(wheel) = ground.traction_coefficient;
    rolling_resistance_.at(wheel) = ground.rolling_resistance;
    tires_.at(wheel).apply(world, { .terrain = terrain_, .origin = window_.origin() }, ground.traction_coefficient);
    passed += tires_.at(wheel).force().drive;
    if (is_front(wheel)) { apply_steering(world, wheel); }
  }
  actuators_.acceleration = passed / params_.body.mass;
  apply_drag(world);

  const auto axles = axle_torques(traction);
  const double inertia = spin_inertia(params_, wheels_);
  const double sign = sign_of(direction_);
  const double top_speed = travel_limits(params_.longitudinal, direction_).max_speed;
  for (std::size_t wheel = 0; wheel < wheel_count; ++wheel) {
    const auto& tire = tires_.at(wheel);
    // [N·m] Along the travel. The differential of the axle gives each wheel half of its torque.
    const double axle_torque = 0.5 * (is_front(wheel) ? axles.front : axles.rear) * params_.body.mass * tire.rolling_radius();
    // The brake and the rolling resistance act as friction: at most the torque that stops the wheel in this step.
    const double brake = std::max(-axle_torque, 0.0);
    const double most_friction = brake + rolling_resistance_.at(wheel) * tire.load() * tire.rolling_radius();
    const int dof = world.model().jnt_dofadr[joints_.at(wheel).spin];
    const double tire_torque = -tire.force().drive * tire.rolling_radius();
    // [N·m] The torque that brings the wheel to `rate` [rad/s] in this step.
    const auto torque_to_reach = [&](double rate) {
      return inertia * (rate - world.state().qvel[dof]) / world.model().opt.timestep - tire_torque;
    };
    // The motor does not turn the wheel past the speed that it rolls at while the truck drives at its top speed.
    const double top_rate =
      top_speed * rolling_ratio(actuators_.turn, params_.axles, contact_of(params_.axles, wheel)) / tire.rolling_radius();
    const double most_drive = std::max(0.0, sign * torque_to_reach(sign * top_rate));
    const double drive = sign * std::clamp(axle_torque, 0.0, most_drive);
    const double stopping = torque_to_reach(0.0) - drive;
    world.state().qfrc_applied[dof] += drive + std::clamp(stopping, -most_friction, most_friction);
  }
}

// The drivetrain splits the drive between the axles, and the brake balance splits the braking. Per unit mass and
// along the travel.
auto MujocoAckermannPlant::axle_torques(const std::array<double, wheel_count>& traction) const -> AxlePair
{
  if (travel_drive_ < 0.0) {
    return { .front = params_.front_brake_share * travel_drive_,
      .rear = (1.0 - params_.front_brake_share) * travel_drive_ };
  }
  AxleContacts contacts;
  for (std::size_t wheel = 0; wheel < wheel_count; ++wheel) {
    auto& axle = is_front(wheel) ? contacts.front : contacts.rear;
    const double load = tires_.at(wheel).load() / params_.body.mass;
    axle.load += load;
    axle.grip += traction.at(wheel) * load;
  }
  return split_drive(params_.drivetrain, travel_drive_, contacts);
}

void MujocoAckermannPlant::apply_steering(MujocoWorld& world, std::size_t wheel) const
{
  const int joint = joints_.at(wheel).steer;
  const int dof = world.model().jnt_dofadr[joint];
  const double angle = world.state().qpos[world.model().jnt_qposadr[joint]];
  const double target = wheel_angle(actuators_.turn, params_.axles, contact_of(params_.axles, wheel).y());
  const double stiffness = wheels_.steering_inertia * steering_frequency * steering_frequency;
  const double damping = world.model().dof_damping[dof];
  world.state().qfrc_applied[dof] += stiffness * (target - angle) + damping * steering_rate_;
}

void MujocoAckermannPlant::apply_drag(MujocoWorld& world) const
{
  auto& state = world.state();
  const Eigen::Vector3d velocity = Eigen::Map<const Eigen::Vector3d>{ state.qvel };
  const Eigen::Vector3d force = -0.5 * control::air_density * params_.body.drag_area * velocity.norm() * velocity;
  const Eigen::Vector3d no_torque = Eigen::Vector3d::Zero();
  const int truck = truck_id(world);
  mj_applyFT(&world.model(), &state, force.data(), no_torque.data(), state.xipos + 3 * truck, truck, state.qfrc_applied);
}

void MujocoAckermannPlant::update_steering(double commanded, double dt)
{
  const auto& steering = params_.steering;
  const double target = std::clamp(commanded, -steering.max_steering_angle, steering.max_steering_angle);
  steering_rate_ = std::clamp((target - actuators_.turn) / std::max(params_.steering_time_constant, dt),
    -steering.max_steering_rate,
    steering.max_steering_rate);
  actuators_.turn += steering_rate_ * dt;
}

void MujocoAckermannPlant::update_drive_request(double commanded, double dt)
{
  const auto& limits = params_.longitudinal;
  const double target = std::clamp(commanded, -limits.max_deceleration, limits.max_acceleration);
  drive_request_ += (target - drive_request_) / std::max(params_.acceleration_time_constant, dt) * dt;
}

auto MujocoAckermannPlant::body_motion() const -> BodyMotion
{
  BodyMotion motion;
  motion.pose.linear() = attitude(world_);
  motion.pose.translation() = Eigen::Map<const Eigen::Vector3d>{ world_.state().qpos } + window_.origin();
  // MuJoCo gives the velocity of a free body in the map frame, and its angular rate in the axes of the body.
  motion.velocity = Eigen::Map<const Eigen::Vector3d>{ world_.state().qvel };
  motion.angular_rate = Eigen::Map<const Eigen::Vector3d>{ world_.state().qvel + 3 };
  return motion;
}

void MujocoAckermannPlant::read_state()
{
  const auto motion = body_motion();
  const Eigen::Vector3d position = motion.pose.translation();
  const double yaw = motion.heading();
  const auto frame = contact_frame(terrain_, position.x(), position.y(), yaw);
  // The yaw goes on past a half turn, as that of the other plants.
  const double turned = std::remainder(yaw - state_.yaw, 2.0 * std::numbers::pi);
  state_ = { .x = position.x(),
    .y = position.y(),
    .yaw = state_.yaw + turned,
    .speed = motion.velocity.dot(frame.forward) };
  lateral_slip_ = motion.velocity.dot(frame.left);
}

// The mean acceleration of the mount over the step, in the axes of the ground under the truck.
void MujocoAckermannPlant::read_imu(const Eigen::Vector3d& velocity_before, double dt)
{
  const auto motion = body_motion();
  const auto frame = contact_frame(terrain_, state_.x, state_.y, state_.yaw);
  const Eigen::Vector3d acceleration =
    (motion.velocity_of(params_.chassis.imu.translation()) - velocity_before) / dt;
  const Eigen::Vector3d turn_rate = motion.pose.linear() * motion.angular_rate;
  imu_ = { .longitudinal_acceleration = acceleration.dot(frame.forward),
    .lateral_acceleration = acceleration.dot(frame.left),
    .yaw_rate = turn_rate.dot(frame.normal),
    .longitudinal_gravity = -standard_gravity * frame.forward.z(),
    .lateral_gravity = -standard_gravity * frame.left.z(),
    .normal_gravity = standard_gravity * frame.normal.z() };
}

void MujocoAckermannPlant::read_contact_modes()
{
  const auto mode_of = [](const MujocoTire& tire) {
    if (not tire.slides()) { return ContactMode::grips; }
    const auto& motion = tire.motion();
    if (std::abs(motion.slip_speed) < std::abs(motion.lateral_speed)) { return ContactMode::slides; }
    const double surface_speed = motion.ground_speed + motion.slip_speed;
    const bool turns_with_ground = surface_speed * motion.ground_speed >= 0.0;
    const bool slower = std::abs(surface_speed) < std::abs(motion.ground_speed);
    return turns_with_ground and slower ? ContactMode::locks : ContactMode::spins;
  };
  const auto mode_of_axle = [&](std::size_t left, std::size_t right) {
    const auto mode = mode_of(tires_.at(left));
    return mode == ContactMode::grips ? mode_of(tires_.at(right)) : mode;
  };
  axle_contact_modes_ = { .front = mode_of_axle(front_left, front_right), .rear = mode_of_axle(rear_left, rear_right) };
}

// A wheel that rolls free still passes its rolling resistance, so its tread moves a little slower than the ground. The
// slip of a tire is zero when it rolls free, so the speed of such a wheel is the ground speed.
auto MujocoAckermannPlant::spin_speed(std::size_t wheel) const -> double
{
  const double free_rolling = 1.0 + rolling_resistance_.at(wheel) / params_.tires.longitudinal_stiffness;
  return world_.state().qvel[world_.model().jnt_dofadr[joints_.at(wheel).spin]] * tires_.at(wheel).rolling_radius()
         * free_rolling;
}

auto MujocoAckermannPlant::wheel_speed() const -> double
{
  // The steered wheels roll along their heading. Along the body, without slip, they move at the speed of base_link.
  const double front = 0.5 * (spin_speed(front_left) + spin_speed(front_right)) * std::cos(actuators_.turn);
  const double rear = 0.5 * (spin_speed(rear_left) + spin_speed(rear_right));
  switch (params_.drivetrain.driven_axles) {
  case control::DrivenAxles::front:
    return front;
  case control::DrivenAxles::rear:
    return rear;
  case control::DrivenAxles::all:
    return 0.5 * (front + rear);
  }
  return rear;
}

auto MujocoAckermannPlant::wheel_loads() const -> std::array<double, wheel_count>
{
  std::array<double, wheel_count> loads{};
  std::ranges::transform(tires_, loads.begin(), &MujocoTire::load);
  return loads;
}

auto MujocoAckermannPlant::rear_axle_roll() const -> double
{
  const int axle = mj_name2id(&world_.model(), mjOBJ_BODY, rear_axle_name);
  const int body = axle < 0 ? truck_id(world_) : axle;
  // The third row of the turn of the body holds the heights of its axes, and the second axis points left.
  return std::asin(std::clamp(world_.state().xmat[9 * body + 7], -1.0, 1.0));
}

auto MujocoAckermannPlant::ground_normal() const -> Eigen::Vector3d
{
  const auto ground_at = [this](const Eigen::Isometry3d& contact) -> Eigen::Vector3d {
    const Eigen::Vector2d offset = Eigen::Rotation2Dd{ state_.yaw } * contact.translation().head<2>();
    const Eigen::Vector2d place = Eigen::Vector2d{ state_.x, state_.y } + offset;
    return { place.x(), place.y(), terrain_.height(place.x(), place.y()) };
  };
  const auto& axles = params_.axles;
  const Eigen::Vector3d to_front_right = ground_at(axles.front_right) - ground_at(axles.rear_left);
  const Eigen::Vector3d to_front_left = ground_at(axles.front_left) - ground_at(axles.rear_right);
  return to_front_right.cross(to_front_left).normalized();
}

auto MujocoAckermannPlant::tilt() const -> double
{
  return std::acos(std::clamp(ground_normal().dot(attitude(world_).col(2)), -1.0, 1.0));
}

auto MujocoAckermannPlant::rolled_over() const -> bool
{
  const Eigen::Vector3d up = attitude(world_).transpose() * ground_normal();
  if (up.z() <= 0.0) { return true; }
  const auto geometry = control::tipping_geometry(params_.chassis, control::support_polygon(params_.axles));
  // From the center of mass straight down to the ground, this far along the axes of the body.
  const double along = -geometry.height * up.x() / up.z();
  const double across = -geometry.height * up.y() / up.z();
  return along < -geometry.behind or along > geometry.ahead or across < -geometry.right or across > geometry.left;
}

}// namespace sim
