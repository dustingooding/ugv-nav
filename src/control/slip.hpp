#pragma once

#include "control/terrain.hpp"
#include "control/vehicle_body.hpp"
#include "control/vehicle_state.hpp"

namespace control {

struct LateralSlip
{
  double velocity{};// new body-lateral slip velocity [m/s], positive = toward
                    // the left of the heading
  double displacement_east{};// map-frame slip displacement this step [m]
  double displacement_north{};
  double acceleration{};// body-lateral acceleration the ground delivered: tyre force plus cross-slope gravity [m/s²]
};

// The in-plane pull of gravity across the heading of `pose`, positive to the left [m/s²].
auto lateral_gravity(const Terrain& terrain, const VehicleState& pose) -> double;

// One step of point-mass lateral slip under a friction circle. The tyres must
// supply the lateral force to curve the velocity with the heading (`yaw_rate *
// longitudinal_speed`) and to resist the cross-slope pull of gravity, within
// the budget left after longitudinal use: sqrt((μ g cosθ)² − tractive_accel²).
// When the demand exceeds that budget the force saturates and the vehicle
// slides (understeer on a slick corner, downhill on a side slope).
//
// `body` is the surface-effective body (grip already applied). `tractive_accel`
// is the magnitude of the drive/brake acceleration already drawing on the
// friction circle. When grip is ample the result is zero slip — identical to
// the kinematic model.
auto update_lateral_slip(double lateral_velocity,
  const VehicleState& pose,
  double longitudinal_speed,
  double yaw_rate,
  double tractive_accel,
  const Terrain& terrain,
  const VehicleBody& body,
  double dt) -> LateralSlip;

}// namespace control
