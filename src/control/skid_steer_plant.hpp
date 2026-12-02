#pragma once

#include <utility>

#include "control/skid_steer_model.hpp"
#include "control/surface.hpp"
#include "control/surface_contact.hpp"
#include "control/terrain.hpp"
#include "control/vehicle_body.hpp"
#include "control/vehicle_plant.hpp"

namespace control {

struct SkidSteerPlantParams
{
  SkidSteerModel geometry{};// true track width and limits
  double track_time_constant{ 0.15 };
  double max_track_acceleration{ 4.0 };
  // Fraction of the kinematic yaw rate actually achieved; < 1 models track slip
  // while skidding.
  double turn_efficiency{ 0.9 };
  LongitudinalLimits longitudinal{ .max_acceleration = 5.0, .max_deceleration = 3.0, .max_speed = 4.0 };
  // Tracked vehicles: high rolling resistance, low top speed, modest power. Tracks grip loose ground well, so the
  // drive can still climb on mud, where rolling resistance takes most of the traction.
  VehicleBody body{ .mass = 600.0,
    .rolling_resistance = 0.06,
    .drag_area = 0.8,
    .traction_coefficient = 0.9,
    .max_drive_power = 8'000.0 };
  // Tracks grip over a long patch: they keep their grip to a higher slip and lose little of it sliding.
  TractionCurve tracks{ .longitudinal_stiffness = 13.5, .cornering_stiffness = 18.0, .sliding_fraction = 0.9 };
};

// Skid-steer drive: the drive acceleration command (limited by traction and
// power), less the road load from grade, rolling resistance and drag, is
// integrated into a body velocity setpoint. That setpoint and the yaw rate
// command are mixed into left/right track speed targets, which lagged,
// acceleration-limited, saturating track drives follow. Laterally it slides
// when a side slope exceeds the friction circle. The brakes hold it on grades
// it can grip.
class SkidSteerPlant
{
public:
  SkidSteerPlant(SkidSteerPlantParams params,
    VehicleState initial_state,
    Terrain terrain = {},
    SurfaceField surface = {});

  void step(const ControlInput& command, double dt);
  void reset(const VehicleState& state);
  void set_params(const SkidSteerPlantParams& params) { params_ = params; }
  void set_terrain(Terrain terrain);
  void set_surface(SurfaceField surface) { surface_ = std::move(surface); }
  void displace(double lateral_offset, double yaw_offset);

  [[nodiscard]] auto state() const -> const VehicleState& { return state_; }
  [[nodiscard]] auto actuators() const -> const ControlInput& { return actuators_; }
  [[nodiscard]] auto params() const -> const SkidSteerPlantParams& { return params_; }
  [[nodiscard]] auto terrain() const -> const Terrain& { return terrain_; }
  [[nodiscard]] auto surface() const -> const SurfaceField& { return surface_; }
  [[nodiscard]] auto net_acceleration() const -> double { return net_acceleration_; }
  [[nodiscard]] auto lateral_slip() const -> double { return control::lateral_slip(contact_, terrain_); }
  [[nodiscard]] auto imu() const -> ImuReading { return imu_; }
  [[nodiscard]] auto left_track_speed() const -> double { return left_track_speed_; }
  [[nodiscard]] auto right_track_speed() const -> double { return right_track_speed_; }
  // Mean track speed [m/s], as the track encoders read it: ahead of the ground while the tracks spin.
  [[nodiscard]] auto wheel_speed() const -> double { return 0.5 * (left_track_speed_ + right_track_speed_); }
  // Drive the track motors apply, per unit mass [m/s²], as their torque sensors read it: running at the speed asked,
  // they apply what the tracks pass to the ground.
  [[nodiscard]] auto applied_drive() const -> double { return applied_drive_; }

private:
  // Returns the drive acceleration actually applied.
  auto update_speed_setpoint(const VehicleBody& body, double commanded_acceleration, double dt) -> double;
  [[nodiscard]] auto track_toward(double current, double target, double dt) const -> double;

  SkidSteerPlantParams params_;
  VehicleState state_;
  Terrain terrain_;
  SurfaceField surface_;
  ContactState contact_;
  ControlInput actuators_{};// achieved drive acceleration and yaw rate
  double net_acceleration_{};
  double speed_setpoint_{};
  double left_track_speed_{};
  double right_track_speed_{};
  double applied_drive_{};
  ImuReading imu_{};
};

static_assert(VehiclePlant<SkidSteerPlant>);

}// namespace control
