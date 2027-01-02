#include "estimation/slope_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <Eigen/Geometry>

namespace estimation {

namespace {
  auto square(double value) -> double { return value * value; }

  // How the gradient (east, north) of a plane with this unit normal, -n_xy / n_z, changes with a turn of the plane in
  // the map frame.
  auto gradient_by_turn(const Eigen::Vector3d& normal) -> Eigen::Matrix<double, 2, 3>
  {
    Eigen::Matrix<double, 2, 3> by_normal;
    by_normal << -1.0, 0.0, normal.x() / normal.z(), 0.0, -1.0, normal.y() / normal.z();
    by_normal /= normal.z();
    // A turn moves the normal by turn × normal.
    Eigen::Matrix3d normal_by_turn;
    normal_by_turn << 0.0, normal.z(), -normal.y(), -normal.z(), 0.0, normal.x(), normal.y(), -normal.x(), 0.0;
    return by_normal * normal_by_turn;
  }

  // The time by which a second-order response follows a slow change late.
  auto response_delay(const control::SuspensionResponse& suspension) -> double
  {
    if (suspension.frequency <= 0.0) { return 0.0; }
    return 2.0 * suspension.damping / (2.0 * std::numbers::pi * suspension.frequency);
  }
}// namespace

SlopeEstimator::SlopeEstimator(const SlopeParams& params)
  : params_{ params }, lag_{ std::max(0.0, response_delay(params.suspension) - params.motion_delay) }
{}

void SlopeEstimator::update(const BaseLinkState& state, const control::ImuReading& motion, double dt)
{
  if (dt <= 0.0) { return; }
  const auto& suspension = params_.suspension;
  steady_ = { suspension.roll_gradient * motion.lateral_acceleration,
    -suspension.pitch_gradient * motion.longitudinal_acceleration };
  deflection_ += dt / (lag_ + dt) * (steady_ - deflection_);

  const double gain = dt / (params_.trend_time_constant + dt);
  slow_deflection_ += gain * (deflection_ - slow_deflection_);
  const Eigen::Vector3d normal = ground_axes(state).col(2);
  const Eigen::Vector2d body_rate = gradient_by_turn(normal) * state.attitude * state.angular_rate;
  gradient_rate_ += gain * (body_rate - gradient_rate_);
  rate_noise_ = params_.angular_rate_noise * std::sqrt(gain / (2.0 - gain));
}

auto SlopeEstimator::ground_axes(const BaseLinkState& state) const -> Eigen::Matrix3d
{
  const Eigen::Matrix3d body_on_ground = (Eigen::AngleAxisd{ deflection_.y(), Eigen::Vector3d::UnitY() }
                                          * Eigen::AngleAxisd{ deflection_.x(), Eigen::Vector3d::UnitX() })
                                           .toRotationMatrix();
  return state.attitude * body_on_ground.transpose();
}

auto SlopeEstimator::slope(const BaseLinkState& state) const -> control::GroundSlope
{
  const Eigen::Matrix3d axes = ground_axes(state);
  const Eigen::Vector3d normal = axes.col(2);
  const auto by_turn = gradient_by_turn(normal);
  // The lag does not show how the body swings toward the steady deflection.
  const Eigen::Array2d deflection_variance = square(params_.least_deflection_deviation)
                                             + (params_.deflection_error * deflection_).array().square()
                                             + (steady_ - deflection_).array().square();
  const Eigen::Vector3d turn_variance{ deflection_variance.x(), deflection_variance.y(), 0.0 };
  const Eigen::Matrix3d turn_covariance =
    state.covariance.topLeftCorner<3, 3>() + axes * turn_variance.asDiagonal() * axes.transpose();

  Eigen::Vector2d gradient = -normal.head<2>() / normal.z();
  Eigen::Matrix2d covariance = by_turn * turn_covariance * by_turn.transpose();

  // The vehicle climbs by the gradient times its horizontal velocity. The rest is an error of one of the two readings.
  const Eigen::Vector2d travel = state.velocity.head<2>();
  const Eigen::Vector3d off_ground{ -gradient.x(), -gradient.y(), 1.0 };
  const double climb_error = off_ground.dot(state.velocity);
  const Eigen::Vector2d gradient_with_velocity = by_turn * state.covariance.topRightCorner<3, 3>() * off_ground;
  const Eigen::Vector2d shared = gradient_with_velocity - covariance * travel;
  const double variance = off_ground.dot(state.covariance.bottomRightCorner<3, 3>() * off_ground)
                          - 2.0 * travel.dot(gradient_with_velocity) + travel.dot(covariance * travel)
                          + square(params_.bounce_deviation);
  gradient -= shared * climb_error / variance;
  covariance -= shared * shared.transpose() / variance;
  return { .east = gradient.x(), .north = gradient.y(), .covariance = covariance };
}

auto SlopeEstimator::trend(const BaseLinkState& state) const -> std::optional<control::SlopeTrend>
{
  const double speed = state.velocity.head<2>().norm();
  if (speed < params_.least_trend_speed) { return std::nullopt; }
  const Eigen::Matrix3d axes = ground_axes(state);
  const Eigen::Vector2d forward = state.attitude.col(0).head<2>().normalized();
  const double speed_along = state.velocity.head<2>().dot(forward) < 0.0 ? -speed : speed;
  const Eigen::Vector2d deflection_rate = (deflection_ - slow_deflection_) / params_.trend_time_constant;
  const double sway = forward.dot(gradient_by_turn(axes.col(2)) * axes.leftCols<2>() * deflection_rate);
  // The lag gives the size of the sway but not its course, so the deviation is all of it.
  const double deviation = std::hypot(rate_noise_, state.angular_rate_deviation, sway);
  return control::SlopeTrend{ .change_per_meter = (forward.dot(gradient_rate_) - sway) / speed_along,
    .standard_deviation = deviation / speed };
}

}// namespace estimation
