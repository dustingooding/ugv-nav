#pragma once

#include <utility>

#include "control/ackermann_model.hpp"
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
  TractionCurve tyres{};
};

// Kinematic bicycle steering a point mass on the terrain surface (see
// step_contact), driven through lagged, rate-limited and saturated steering and
// drive actuators. The drive is limited by power here and by the friction cone
// on the ground; gravity, rolling resistance and drag act as forces, and the
// vehicle slides when cornering, braking or a side slope asks for more grip
// than the surface has. It does not roll backwards. Drive or braking beyond the
// grip spins the driven wheels up or locks them; they grip again once the
// demand falls back within it.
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
  // Rate of change of speed over the last step, including the road load.
  [[nodiscard]] auto net_acceleration() const -> double { return net_acceleration_; }
  // Current body-lateral slip velocity [m/s]; nonzero when the tyres have
  // broken loose.
  [[nodiscard]] auto lateral_slip() const -> double { return control::lateral_slip(contact_, terrain_); }
  [[nodiscard]] auto imu() const -> ImuReading { return imu_; }
  // Surface speed of the driven wheels [m/s], as their wheel-speed sensors read it.
  [[nodiscard]] auto wheel_speed() const -> double { return contact_.wheel_speed; }
  // Drive the motor applies at the driven wheels, per unit mass [m/s²], as its torque sensor reads it: what the tyres
  // pass while they grip, more while they spin.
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
  ControlInput actuators_{};// achieved drive acceleration and wheel angle
  double drive_request_{};// lagged actuator demand
  double applied_drive_{};
  double net_acceleration_{};
  ImuReading imu_{};
};

static_assert(VehiclePlant<AckermannPlant>);

}// namespace control
