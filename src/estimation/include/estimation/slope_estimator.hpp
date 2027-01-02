#pragma once

#include <optional>

#include <Eigen/Dense>

#include "control/chassis.hpp"
#include "control/state_estimate.hpp"
#include "control/vehicle_state.hpp"

namespace estimation {

// The motion of base_link as the filter knows it.
struct BaseLinkState
{
  Eigen::Matrix3d attitude{ Eigen::Matrix3d::Identity() };// turns the axes of base_link into the map frame
  Eigen::Vector3d velocity{ Eigen::Vector3d::Zero() };// [m/s] in the map frame
  Eigen::Vector3d angular_rate{ Eigen::Vector3d::Zero() };// [rad/s] in the axes of base_link
  // Of the turn of the attitude in the map frame [rad] and the velocity [m/s], in this order.
  Eigen::Matrix<double, 6, 6> covariance{ Eigen::Matrix<double, 6, 6>::Zero() };
  double angular_rate_deviation{};// [rad/s] of the part of the angular rate that does not average out
};

struct SlopeParams
{
  control::SuspensionResponse suspension{};
  double motion_delay{ 0.03 };// [s] the delay of the acceleration that `update` gets (see control::LeverArmFilter)
  double deflection_error{ 0.3 };// what the suspension model misses, a fraction of the deflection
  double least_deflection_deviation{ 0.002 };// [rad]
  double bounce_deviation{ 0.03 };// [m/s] of the velocity of base_link away from the ground
  double angular_rate_noise{ 0.002 };// [rad/s] the white noise of the gyro
  double trend_time_constant{ 0.2 };// [s]
  double least_trend_speed{ 0.5 };// [m/s] a slower vehicle shows no trend
};

// The slope of the ground under the vehicle, from two readings:
// - The attitude of the body, less the deflection of its suspension. The deflection is the gradient of the suspension
//   times the acceleration, with a first-order lag.
// - The movement: base_link moves along the ground. The deflection has no part in it, but it needs speed, and it
//   shows the slope only in the direction of the movement.
//
// The filter gives the errors of both, so the estimate uses their joint covariance.
//
// The trend is the turn of the ground under the vehicle over its speed along the nose, negative when it backs
// up. It comes from the gyro, so the corrections of the filter do not step it.
class SlopeEstimator
{
public:
  explicit SlopeEstimator(const SlopeParams& params);

  // The next IMU reading: `motion` is the motion of base_link that it gives, `dt` [s] after the last one.
  void update(const BaseLinkState& state, const control::ImuReading& motion, double dt);

  [[nodiscard]] auto slope(const BaseLinkState& state) const -> control::GroundSlope;

  // Along the heading. Empty while the vehicle hardly moves.
  [[nodiscard]] auto trend(const BaseLinkState& state) const -> std::optional<control::SlopeTrend>;

private:
  // The roll and the pitch [rad] of the body on its suspension, about the x and the y axis of base_link.
  using Deflection = Eigen::Vector2d;

  // The axes of the ground under the vehicle in the map frame: forward, left and normal.
  [[nodiscard]] auto ground_axes(const BaseLinkState& state) const -> Eigen::Matrix3d;

  SlopeParams params_;
  double lag_{};// [s] of the deflection behind the acceleration that `update` gets
  Deflection steady_{ Deflection::Zero() };// the deflection that the acceleration holds
  Deflection deflection_{ Deflection::Zero() };
  Deflection slow_deflection_{ Deflection::Zero() };// with the time constant of the trend
  Eigen::Vector2d gradient_rate_{ Eigen::Vector2d::Zero() };// [1/s] of the gradient of the ground (east, north)
  double rate_noise_{};// [rad/s] of the filtered angular rate
};

}// namespace estimation
