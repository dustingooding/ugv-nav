#pragma once

#include <utility>

#include "control/ackermann_model.hpp"
#include "control/surface.hpp"
#include "control/terrain.hpp"
#include "control/terrain_aware_model.hpp"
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
};

// Kinematic bicycle on a height field, driven through lagged, rate-limited and
// saturated steering and drive actuators. Longitudinally a point mass: drive
// (limited by traction and power) against grade, rolling resistance and drag.
// Laterally it slides when cornering or a side slope exceeds the friction
// circle (surface grip × load). The brakes hold it on any slope grade it can
// grip, so it does not roll back down a fall-line it can hold.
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
  void set_terrain(Terrain terrain) { terrain_ = std::move(terrain); }
  void set_surface(SurfaceField surface) { surface_ = std::move(surface); }
  void displace(double lateral_offset, double yaw_offset) { state_ = displaced(state_, lateral_offset, yaw_offset); }

  [[nodiscard]] auto state() const -> const VehicleState& { return state_; }
  [[nodiscard]] auto actuators() const -> const ControlInput& { return actuators_; }
  [[nodiscard]] auto params() const -> const AckermannPlantParams& { return params_; }
  [[nodiscard]] auto terrain() const -> const Terrain& { return terrain_; }
  [[nodiscard]] auto surface() const -> const SurfaceField& { return surface_; }
  // Rate of change of speed over the last step, including the road load.
  [[nodiscard]] auto net_acceleration() const -> double { return net_acceleration_; }
  // Current body-lateral slip velocity [m/s]; nonzero when the tyres have
  // broken loose.
  [[nodiscard]] auto lateral_slip() const -> double { return lateral_slip_; }
  [[nodiscard]] auto imu() const -> ImuReading { return imu_; }

private:
  void update_steering(double commanded, double dt);
  void update_drive_request(double commanded, double dt);
  [[nodiscard]] auto effective_body() const -> VehicleBody;
  [[nodiscard]] auto achievable_drive(const VehicleBody& body) const -> double;
  [[nodiscard]] auto held_by_brakes(const TerrainAwareModel<AckermannModel>& dynamics) const -> bool;

  AckermannPlantParams params_;
  VehicleState state_;
  Terrain terrain_;
  SurfaceField surface_;
  ControlInput actuators_{};// achieved drive acceleration and wheel angle
  double drive_request_{};// lagged actuator demand
  double net_acceleration_{};
  double lateral_slip_{};
  ImuReading imu_{};
};

static_assert(VehiclePlant<AckermannPlant>);

}// namespace control
