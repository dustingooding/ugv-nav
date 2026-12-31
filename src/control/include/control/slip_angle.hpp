#pragma once

#include <optional>

#include "control/axle_grip.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// [rad] The angle between the heading of the tires of an axle and their path, positive while they push to the left.
struct SlipAngles
{
  double front{};
  double rear{};
};

// The slip angles of linear tires for the side forces that the IMU shows. The side force of an axle and its load come
// from axle_shares: a drive or a climb takes load from the front axle, which then needs a larger angle for its force.
// `cornering_stiffness`: side force per unit normal load, per radian of slip angle.
auto linear_slip_angles(const AxleGripLayout& vehicle, double cornering_stiffness, const ImuReading& imu) -> SlipAngles;

struct SlipAngleParams
{
  // Force per unit normal load, per radian of slip angle. Zero: tires with no slip angle, so there is no allowance.
  double cornering_stiffness{ 0.0 };
  // The fraction by which the true stiffness can be less than the stated one.
  double cornering_stiffness_tolerance{ 0.5 };
  // How much larger than on a linear tire the slip angle can be while the tires grip. The curve of a tire bends: at 80%
  // of its grip the factor is 1.6, and at its peak 3.
  double margin{ 1.2 };
  // The fraction of a slip angle by which the axles can differ beyond their forces and loads: the tires or their
  // pressures are not equal, or the rolling resistance of unequal loads left and right turns the vehicle.
  double axle_mismatch{ 0.1 };
  // [s] The time constant of the filter that gives the change of the slip angle. A shorter one passes more of the noise
  // of the accelerometer.
  double change_time_constant{ 0.1 };

  auto operator==(const SlipAngleParams&) const -> bool = default;
};

// The part of a turn that tires which grip can leave out, because they need slip angles for their side forces:
// - The yaw rate is v/L · (tan δ − (α_front − α_rear)), so it is less than the steering asks while α_front is larger.
// - The rear axle moves sideways at −v·α_rear. While that angle builds up, the lateral acceleration is less than the
//   speed times the yaw rate.
// These are allowances and no corrections: a difference within them is no slide. Each is zero or more. The stiffness is
// uncertain, and the tires can also have no slip angle.
class SlipAngleAllowance
{
public:
  explicit SlipAngleAllowance(SlipAngleParams params) : params_{ params } {}

  void update(const AxleGripLayout& vehicle, const ImuReading& imu, double speed, double elapsed);
  // The next update compares nothing with the readings before it.
  void reset();

  // [rad/s] For a steering that asks for a yaw rate of the sign of `steered`.
  [[nodiscard]] auto yaw_rate(double steered) const -> double;
  // [m/s²] For a turn that needs a tire force of the sign of `demanded`.
  [[nodiscard]] auto lateral_acceleration(double demanded) const -> double;

private:
  // How many times larger than the linear angle for the stated stiffness the slip angle can be.
  [[nodiscard]] auto largest_factor() const -> double;

  SlipAngleParams params_;
  std::optional<double> side_speed_;// [m/s] v·α_rear after the filter
  double yaw_rate_loss_{};// [rad/s] on linear tires, positive to the left
  double yaw_rate_mismatch_{};// [rad/s] on linear tires, to either side (see SlipAngleParams::axle_mismatch)
  double lateral_loss_{};// [m/s²] on linear tires, positive to the left
};

}// namespace control
