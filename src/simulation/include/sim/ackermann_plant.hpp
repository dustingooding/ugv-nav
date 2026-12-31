#pragma once

#include <utility>

#include "control/chassis.hpp"
#include "control/drive_command.hpp"
#include "control/drivetrain.hpp"
#include "control/imu_mount.hpp"
#include "control/surface.hpp"
#include "control/terrain.hpp"
#include "control/vehicle_body.hpp"
#include "sim/tire.hpp"
#include "sim/vehicle_plant.hpp"
#include "sim/wheeled_body.hpp"

namespace sim {

using control::AxleContacts;
using control::AxlePair;
using control::Axles;
using control::Chassis;
using control::ControlInput;
using control::DriveCommand;
using control::Drivetrain;
using control::ImuReading;
using control::LongitudinalLimits;
using control::MountedImuReading;
using control::SurfaceField;
using control::Terrain;
using control::VehicleBody;
using control::VehicleState;

struct SteeringLimits
{
  double max_steering_angle{ 0.55 };
  double max_steering_rate{ 0.7 };
};

struct AxleContactModes
{
  ContactMode front{ ContactMode::grips };
  ContactMode rear{ ContactMode::grips };
};

struct AckermannPlantParams
{
  SteeringLimits steering{};
  Axles axles{};// the true wheelbase
  Chassis chassis{};
  double steering_time_constant{ 0.15 };
  double acceleration_time_constant{ 0.25 };
  LongitudinalLimits longitudinal{};
  VehicleBody body{};
  TractionCurve tires{};
  Drivetrain drivetrain{};
  double front_brake_share{ 0.6 };// fraction of the brake force on the front axle
};

// A rigid body on two axles (a bicycle model) that rides the terrain surface (see step_wheeled_body).
// - Lagged, rate-limited and saturated actuators drive the steering, the drive and the brakes.
// - The drivetrain splits the drive between the axles. The brake balance splits the braking. Power limits the drive.
// - Each axle has its own normal load (the static weight split and the load transfer from the tire forces), the grip
//   of the ground under it, and its own wheel speed.
// - Gravity, rolling resistance and drag act as forces.
// - The tire forces turn the body. An axle that cannot carry its force slides: the front axle understeers, the rear
//   axle oversteers.
// - The vehicle moves only the way of its gear. It changes the gear only at rest (see gear_after_request).
// - Drive or braking that is larger than the grip of an axle spins or locks its wheels. They grip again when the demand
//   is within the grip.
class AckermannPlant
{
public:
  AckermannPlant(AckermannPlantParams params,
    VehicleState initial_state,
    Terrain terrain = {},
    SurfaceField surface = {});

  void step(const DriveCommand& command, double dt);
  void reset(const VehicleState& state);
  void set_params(const AckermannPlantParams& params) { params_ = params; }
  void set_terrain(Terrain terrain);
  // Takes the elevation of more ground. The ground under the vehicle is the same, so its body moves on as it does.
  void extend_terrain(Terrain terrain) { terrain_ = std::move(terrain); }
  void set_surface(SurfaceField surface) { surface_ = std::move(surface); }
  void displace(double lateral_offset, double yaw_offset);

  [[nodiscard]] auto state() const -> const VehicleState& { return state_; }
  // The gear that the vehicle is in.
  [[nodiscard]] auto travel_direction() const -> TravelDirection { return direction_; }
  [[nodiscard]] auto actuators() const -> const ControlInput& { return actuators_; }
  [[nodiscard]] auto params() const -> const AckermannPlantParams& { return params_; }
  [[nodiscard]] auto terrain() const -> const Terrain& { return terrain_; }
  [[nodiscard]] auto surface() const -> const SurfaceField& { return surface_; }
  // Rate of change of speed over the last step, with the road load.
  [[nodiscard]] auto net_acceleration() const -> double { return net_acceleration_; }
  // [m/s] Lateral slip velocity of the body. It is not zero when the tires slide.
  [[nodiscard]] auto lateral_slip() const -> double { return sim::lateral_slip(body_, terrain_); }
  // What the IMU at its mount (`Chassis::imu`) reads, in its own axes.
  [[nodiscard]] auto imu() const -> MountedImuReading { return at_mount(imu_, params_.chassis.imu); }
  // [m/s] Speed of the vehicle that its driven wheels show, as the wheel-speed sensors give it: the mean of the driven
  // axles, with the speed of the steered wheels taken along the body. Without slip it is the speed of base_link.
  [[nodiscard]] auto wheel_speed() const -> double;
  // [m/s] Surface speed of the wheels of each axle.
  [[nodiscard]] auto axle_wheel_speeds() const -> AxlePair;
  // How each axle met the ground in the last step.
  [[nodiscard]] auto axle_contact_modes() const -> const AxleContactModes& { return axle_contact_modes_; }
  // [m/s²] Drive that the motor applies at the driven wheels, per unit mass, as its torque sensor reads it. It is
  // positive toward the nose, so the drive of a vehicle that backs up is negative and its braking is positive. While the
  // tires grip, this is the force that they pass. While the wheels spin, it is more.
  [[nodiscard]] auto applied_drive() const -> double { return applied_drive_; }

private:
  void update_steering(double commanded, double dt);
  void update_drive_request(double commanded, double dt);
  [[nodiscard]] auto ground_under(const Eigen::Isometry3d& contact) const -> VehicleBody;
  [[nodiscard]] auto power_limited(double drive) const -> double;
  [[nodiscard]] auto axle_torques(double drive, const AxleContacts& axles) const -> AxlePair;
  [[nodiscard]] auto body_geometry() const -> BodyGeometry;

  AckermannPlantParams params_;
  VehicleState state_;
  Terrain terrain_;
  SurfaceField surface_;
  WheeledBodyState body_;
  TravelDirection direction_{ TravelDirection::forward };
  ControlInput actuators_{};// drive acceleration and wheel angle that the actuators give
  double drive_request_{};// lagged actuator demand, along the travel
  double applied_drive_{};
  double net_acceleration_{};
  double longitudinal_force_{};// ground force along the body in the last step, for the load transfer
  ImuReading imu_{};// at the mount point, in the axes of base_link
  AxleContactModes axle_contact_modes_{};
};

static_assert(VehiclePlant<AckermannPlant>);
static_assert(HasTravelDirection<AckermannPlant>);
static_assert(HasVehicleSensors<AckermannPlant>);
static_assert(HasAxleContacts<AckermannPlant>);

}// namespace sim
