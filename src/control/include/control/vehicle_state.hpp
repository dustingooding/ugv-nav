#pragma once

#include <Eigen/Dense>

#include "control/vehicle_body.hpp"

namespace control {

inline constexpr int state_size = 4;
inline constexpr int input_size = 2;

using StateVector = Eigen::Matrix<double, state_size, 1>;
using InputVector = Eigen::Matrix<double, input_size, 1>;
using StateMatrix = Eigen::Matrix<double, state_size, state_size>;
using InputMatrix = Eigen::Matrix<double, state_size, input_size>;

// Pose of the vehicle reference point (rear axle for Ackermann, geometric center for skid-steer) and speed.
struct VehicleState
{
  double x{};
  double y{};
  double yaw{};
  double speed{};
};

// The standard deviation of each part of an inertial reading in base_link: the accelerations [m/s²], the yaw rate
// [rad/s] and the yaw acceleration [rad/s²].
struct ImuDeviations
{
  double longitudinal_acceleration{};
  double lateral_acceleration{};
  double yaw_rate{};
  double yaw_acceleration{};
};

// What an inertial unit reports:
// - the body acceleration in the ground plane (as a navigation filter gives it), along the heading and to its left
//   [m/s²],
// - the gyro yaw rate [rad/s], and
// - from its attitude, the cross-slope pull of gravity to the left [m/s²].
struct ImuReading
{
  double longitudinal_acceleration{};
  double lateral_acceleration{};
  double yaw_rate{};
  // [rad/s²] The derivative of the gyro yaw rate, filtered (see YawAccelerationFilter).
  double yaw_acceleration{};
  // [s] The time constant of the filter that the lateral acceleration and the yaw acceleration passed, and the yaw rate
  // did not. Thus the lateral acceleration is later than the yaw rate (see yaw_rate_of_lateral_acceleration).
  double lateral_lag{};
  // [m/s²] The pull of gravity along the body and across it, in the plane of the ground, from the attitude.
  double longitudinal_gravity{};
  double lateral_gravity{};
  // [m/s²] Gravity that pushes the vehicle onto the ground: all of it on level ground, less on a slope.
  double normal_gravity{ standard_gravity };
  // [s] The time at which the unit read the sample.
  double measured_at{};
  ImuDeviations deviations{};
};

// [rad/s] The yaw rate through the filter of the lateral acceleration: the yaw rate to compare it with. A first-order
// filter of time constant τ gives the filtered yaw rate ω_f and its derivative α = (ω − ω_f) / τ.
[[nodiscard]] constexpr auto yaw_rate_of_lateral_acceleration(const ImuReading& imu) -> double
{
  return imu.yaw_rate - imu.lateral_lag * imu.yaw_acceleration;
}

// What the turning input of a vehicle is: the steering angle of its front wheels [rad], or the yaw rate of its body
// [rad/s].
enum class TurnInput { steering_angle, yaw_rate };

// `turn` is the model's turning input: steering angle [rad] for Ackermann, yaw rate [rad/s] for skid-steer.
struct ControlInput
{
  double acceleration{};
  double turn{};

  auto operator==(const ControlInput&) const -> bool = default;
};

auto to_vector(const VehicleState& state) -> StateVector;
auto to_vector(const ControlInput& input) -> InputVector;
auto to_state(const StateVector& vector) -> VehicleState;
auto to_input(const InputVector& vector) -> ControlInput;

struct LongitudinalLimits
{
  double max_acceleration{ 2.5 };
  double max_deceleration{ 5.0 };
  double max_speed{ 20.0 };
  double max_reverse_speed{ 2.0 };// [m/s] positive

  auto operator==(const LongitudinalLimits&) const -> bool = default;
};

// Bounds on the turn input and on how fast it may change (per second).
struct TurnLimits
{
  double max_turn{};
  double max_turn_rate{};
};

// lower <= speed_coefficient * v + turn_coefficient * turn <= upper. The MPC enforces these softly.
struct CoupledLimit
{
  double speed_coefficient{};
  double turn_coefficient{};
  double lower{};
  double upper{};
};

auto is_finite(const VehicleState& state) -> bool;
auto is_finite(const ControlInput& input) -> bool;

// The state with its speed from zero to the highest speed that the vehicle has in either direction of travel. A vehicle
// that rolls faster than its limit in reverse, down a slope, thus still sees its own speed.
auto within_limits(VehicleState state, const LongitudinalLimits& limits) -> VehicleState;

// The input that the drive, the brakes and the turn actuator can give.
auto within_limits(ControlInput input, const LongitudinalLimits& limits, const TurnLimits& turn) -> ControlInput;

}// namespace control
