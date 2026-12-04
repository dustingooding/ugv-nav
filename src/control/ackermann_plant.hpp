#pragma once

#include <utility>

#include "control/ackermann_model.hpp"
#include "control/drivetrain.hpp"
#include "control/surface.hpp"
#include "control/surface_contact.hpp"
#include "control/terrain.hpp"
#include "control/vehicle_body.hpp"
#include "control/vehicle_plant.hpp"

namespace control {

struct AckermannPlantParams
{
  AckermannModel geometry{};// true wheelbase and steering limits
  double steering_time_constant{ 0.15 };
  double acceleration_time_constant{ 0.25 };
  LongitudinalLimits longitudinal{};
  VehicleBody body{};
  TractionCurve tires{};
  Drivetrain drivetrain{};
};

// Kinematic bicycle steering that moves a point mass on the terrain surface (see step_contact).
// - Lagged, rate-limited and saturated actuators drive the steering and the drive.
// - Power and the friction cone of the ground limit the drive.
// - Gravity, rolling resistance and drag act as forces.
// - The vehicle slides when cornering, braking or a side slope needs more grip than the surface has.
// - The vehicle moves forward only.
// - Drive or braking that is larger than the grip spins or locks the driven wheels. They grip again when the demand is
//   within the grip.
class AckermannPlant
{
public:
  AckermannPlant(AckermannPlantParams params,
    VehicleState initial_state,
    Terrain terrain = {},
    SurfaceField surface = {});

  void step(const ControlInput& command, double dt);
  void reset(const VehicleState& state);
  void set_params(const AckermannPlantParams& params) { params_ = params; }
  void set_terrain(Terrain terrain);
  void set_surface(SurfaceField surface) { surface_ = std::move(surface); }
  void displace(double lateral_offset, double yaw_offset);

  [[nodiscard]] auto state() const -> const VehicleState& { return state_; }
  [[nodiscard]] auto actuators() const -> const ControlInput& { return actuators_; }
  [[nodiscard]] auto params() const -> const AckermannPlantParams& { return params_; }
  [[nodiscard]] auto terrain() const -> const Terrain& { return terrain_; }
  [[nodiscard]] auto surface() const -> const SurfaceField& { return surface_; }
  // Rate of change of speed over the last step, with the road load.
  [[nodiscard]] auto net_acceleration() const -> double { return net_acceleration_; }
  // [m/s] Lateral slip velocity of the body. It is not zero when the tires slide.
  [[nodiscard]] auto lateral_slip() const -> double { return control::lateral_slip(contact_, terrain_); }
  [[nodiscard]] auto imu() const -> ImuReading { return imu_; }
  // [m/s] Surface speed of the driven wheels, as their wheel-speed sensors read it.
  [[nodiscard]] auto wheel_speed() const -> double { return contact_.wheel_speed; }
  // [m/s²] Drive that the motor applies at the driven wheels, per unit mass, as its torque sensor reads it. While the
  // tires grip, this is the force that they pass. While the wheels spin, it is more.
  [[nodiscard]] auto applied_drive() const -> double { return applied_drive_; }

private:
  void update_steering(double commanded, double dt);
  void update_drive_request(double commanded, double dt);
  [[nodiscard]] auto effective_body() const -> VehicleBody;
  [[nodiscard]] auto power_limited(double drive, const VehicleBody& body) const -> double;

  AckermannPlantParams params_;
  VehicleState state_;
  Terrain terrain_;
  SurfaceField surface_;
  ContactState contact_;
  ControlInput actuators_{};// drive acceleration and wheel angle that the actuators give
  double drive_request_{};// lagged actuator demand
  double applied_drive_{};
  double net_acceleration_{};
  ImuReading imu_{};
};

static_assert(VehiclePlant<AckermannPlant>);

}// namespace control
