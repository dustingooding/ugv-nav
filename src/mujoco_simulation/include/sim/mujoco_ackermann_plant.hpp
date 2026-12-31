#pragma once

#include <array>
#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "control/surface.hpp"
#include "control/terrain.hpp"
#include "sim/ackermann_plant.hpp"
#include "sim/body_motion.hpp"
#include "sim/ground_window.hpp"
#include "sim/mujoco_tire.hpp"
#include "sim/mujoco_world.hpp"
#include "sim/vehicle_plant.hpp"

namespace sim {

// A rigid axle between the rear wheels, on a spring near each end. The axle moves up and rolls under the body, and its
// roll center is at its middle. Its wheels do not lean on their own.
struct SolidAxleParams
{
  double mass{};// [kg] of the housing and the differential, without the wheels. It is part of the mass of the vehicle.
  double spring_spacing{};// [m] between the left and the right spring
};

// What a body on four sprung wheels needs beyond AckermannPlantParams. The defaults are estimates for the X-Maxx.
struct SprungWheelParams
{
  double wheel_radius{ 0.107 };// [m] without load
  double tire_width{ 0.12 };// [m]
  double wheel_mass{ 0.6 };// [kg] of one wheel with its tire. It is part of the mass of the vehicle.
  double steering_inertia{ 0.01 };// [kg·m²] of the steering and its linkage at one front wheel
  // Of a wheel up and down from its place at rest. For a solid axle, of the axle at each of its springs.
  double bump_travel{ 0.06 };// [m]
  double droop_travel{ 0.05 };// [m]
  double ground_clearance{ 0.10 };// [m] below the body at rest
  double body_height{ 0.355 };// [m] of the top of the body over the ground
  double body_width{ 0.30 };// [m] between the wheels
  double body_friction{ 0.5 };// of the body on the ground
  double tire_stiffness{ 6'000.0 };// [N/m] see MujocoTireParams
  double tire_damping{ 30.0 };// [N·s/m] see MujocoTireParams
  double relaxation_length{ 0.1 };// [m] see ElasticTireParams
  double tire_damping_time{ 0.01 };// [s] see ElasticTireParams
  double longest_time_step{ 0.002 };// [s] of MuJoCo
  std::optional<SolidAxleParams> solid_rear_axle{};// empty: each rear wheel has its own spring, as the front wheels
  GroundWindowParams ground{};// for the body. The wheels touch the terrain itself.
};

enum Wheel { front_left, front_right, rear_left, rear_right };
inline constexpr std::size_t wheel_count = 4;

// An Ackermann vehicle as a rigid body on four sprung wheels, which MuJoCo moves in all six degrees of freedom. It can
// lift a wheel, tip over, slide back down a slope and touch the ground with its body.
// - The actuators, the drivetrain and the brake balance are those of AckermannPlant. The differential of each axle is
//   open: both wheels get the same torque.
// - Each wheel has the tire of this repo (see MujocoTire).
// - The springs follow from the frequency and the damping of `Chassis::suspension`, together with the tires. The pitch and roll of the body
//   follow from the forces: its pitch and roll gradients have no effect.
// - The motor also turns the wheels, so a drive accelerates the vehicle less than its force per unit mass.
class MujocoAckermannPlant
{
public:
  MujocoAckermannPlant(AckermannPlantParams params,
    const VehicleState& initial_state,
    Terrain terrain = {},
    SurfaceField surface = {},
    const SprungWheelParams& wheels = {});

  void step(const DriveCommand& command, double dt);
  void reset(const VehicleState& state);
  void set_params(const AckermannPlantParams& params);
  // Puts the truck on its wheels on new ground. The same ground again changes nothing.
  void set_terrain(Terrain terrain);
  // Takes the elevation of more ground. The body moves on as it does.
  void extend_terrain(Terrain terrain);
  void set_surface(SurfaceField surface) { surface_ = std::move(surface); }
  void displace(double lateral_offset, double yaw_offset);

  // The place of base_link, its heading over the ground, and its speed along that heading, negative when it rolls back.
  [[nodiscard]] auto state() const -> const VehicleState& { return state_; }
  // The gear that the vehicle is in.
  [[nodiscard]] auto travel_direction() const -> TravelDirection { return direction_; }
  [[nodiscard]] auto actuators() const -> const ControlInput& { return actuators_; }
  [[nodiscard]] auto params() const -> const AckermannPlantParams& { return params_; }
  [[nodiscard]] auto terrain() const -> const Terrain& { return terrain_; }
  [[nodiscard]] auto surface() const -> const SurfaceField& { return surface_; }
  [[nodiscard]] auto net_acceleration() const -> double { return net_acceleration_; }
  [[nodiscard]] auto lateral_slip() const -> double { return lateral_slip_; }
  [[nodiscard]] auto imu() const -> MountedImuReading { return at_mount(imu_, params_.chassis.imu); }
  [[nodiscard]] auto wheel_speed() const -> double;
  [[nodiscard]] auto axle_contact_modes() const -> const AxleContactModes& { return axle_contact_modes_; }
  [[nodiscard]] auto applied_drive() const -> double { return sign_of(direction_) * travel_drive_; }

  // The true motion of the body in space, for the sensors on it.
  [[nodiscard]] auto body_motion() const -> BodyMotion;
  // [N] The load on each wheel, in the order of Wheel.
  [[nodiscard]] auto wheel_loads() const -> std::array<double, wheel_count>;
  // [rad] The roll of a solid rear axle in the map, positive with its left side up. For single rear wheels, that of the body.
  [[nodiscard]] auto rear_axle_roll() const -> double;
  // [rad] Between the up axis of the body and the normal of the ground that its wheels would stand on.
  [[nodiscard]] auto tilt() const -> double;
  // The truck leans so far over the ground that its center of mass is past its wheels, or it lies on its side or its roof.
  [[nodiscard]] auto rolled_over() const -> bool;

private:
  // Where the coordinates of a wheel are in the state of MuJoCo.
  struct WheelJoints
  {
    int steer{ -1 };// none on the rear axle
    int spin{};
  };

  [[nodiscard]] auto make_world() const -> MujocoWorld;
  void connect_wheels();
  void place(const VehicleState& state);
  void follow_with_window();
  void apply_forces(MujocoWorld& world);
  void apply_steering(MujocoWorld& world, std::size_t wheel) const;
  void apply_drag(MujocoWorld& world) const;
  void update_steering(double commanded, double dt);
  void update_drive_request(double commanded, double dt);
  void read_state();
  void read_imu(const Eigen::Vector3d& velocity_before, double dt);
  void read_contact_modes();
  // The normal of the ground that the wheels would stand on, with the truck upright at its place and heading.
  [[nodiscard]] auto ground_normal() const -> Eigen::Vector3d;
  [[nodiscard]] auto axle_torques(const std::array<double, wheel_count>& traction) const -> AxlePair;
  [[nodiscard]] auto spin_speed(std::size_t wheel) const -> double;
  [[nodiscard]] auto static_loads() const -> std::array<double, wheel_count>;
  // [m] from the ground to an axle, when the truck is at rest on level ground.
  [[nodiscard]] auto axle_height(std::size_t wheel) const -> double;

  AckermannPlantParams params_;
  SprungWheelParams wheels_;
  Terrain terrain_;
  SurfaceField surface_;
  GroundWindow window_;
  MujocoWorld world_;
  std::vector<MujocoTire> tires_;
  std::array<WheelJoints, wheel_count> joints_{};

  VehicleState state_;
  TravelDirection direction_{ TravelDirection::forward };
  ControlInput actuators_{};
  double steering_rate_{};// [rad/s] of the lagged steering
  double drive_request_{};// along the travel
  double travel_drive_{};// of the motor or the brakes, along the travel
  std::array<double, wheel_count> rolling_resistance_{};// of the ground under each wheel
  double net_acceleration_{};
  double lateral_slip_{};
  ImuReading imu_{};
  AxleContactModes axle_contact_modes_{};
};

static_assert(VehiclePlant<MujocoAckermannPlant>);
static_assert(HasVehicleSensors<MujocoAckermannPlant>);
static_assert(HasAxleContacts<MujocoAckermannPlant>);
static_assert(HasBodyMotion<MujocoAckermannPlant>);
static_assert(HasTravelDirection<MujocoAckermannPlant>);
static_assert(CanRollOver<MujocoAckermannPlant>);

}// namespace sim
