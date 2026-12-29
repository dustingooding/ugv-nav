#include "control/state_estimate.hpp"

#include <algorithm>
#include <cmath>

namespace control {

namespace {
  auto deviation_in(const Eigen::Vector2d& direction, const Eigen::Matrix2d& covariance) -> double
  {
    return std::sqrt(std::max(0.0, direction.dot(covariance * direction)));
  }
}// namespace

auto GroundSlope::along(double yaw) const -> double { return east * std::cos(yaw) + north * std::sin(yaw); }

auto GroundSlope::across(double yaw) const -> double { return -east * std::sin(yaw) + north * std::cos(yaw); }

auto GroundSlope::deviation_along(double yaw) const -> double
{
  return deviation_in({ std::cos(yaw), std::sin(yaw) }, covariance);
}

auto GroundSlope::deviation_across(double yaw) const -> double
{
  return deviation_in({ -std::sin(yaw), std::cos(yaw) }, covariance);
}

auto StateEstimate::position_standard_deviation() const -> double
{
  const Eigen::Matrix2d position = pose_covariance.topLeftCorner<2, 2>();
  const double mean = 0.5 * position.trace();
  const double half_difference = 0.5 * (position(0, 0) - position(1, 1));
  const double largest = mean + std::hypot(half_difference, position(0, 1));
  return std::sqrt(std::max(0.0, largest));
}

auto statuses_of_finite_values(const StateEstimate& estimate) -> EstimateStatuses
{
  const auto& state = estimate.state;
  const auto& odom_to_map = estimate.odom_to_map;
  const bool timed = std::isfinite(estimate.valid_at);
  const bool placed = std::isfinite(state.x) and std::isfinite(state.y) and odom_to_map.translation.allFinite()
                      and std::isfinite(odom_to_map.rotation);
  auto statuses = estimate.status;
  if (not timed or not placed) { statuses.position = EstimateStatus::invalid; }
  if (not timed or not std::isfinite(state.yaw)) { statuses.heading = EstimateStatus::invalid; }
  if (not timed or not std::isfinite(state.speed)) { statuses.speed = EstimateStatus::invalid; }
  return statuses;
}

auto exact_estimate(const VehicleState& state, double valid_at) -> StateEstimate
{
  return { .valid_at = valid_at,
    .state = state,
    .status = { .position = EstimateStatus::aligned,
      .heading = EstimateStatus::aligned,
      .speed = EstimateStatus::aligned },
    .position_source = PositionSource::ground_truth };
}

// The body's forward axis is the heading projected onto the ground plane, and its left axis is the normal × forward.
// With f_z, l_z and n_z the up components of the forward axis, the left axis and the normal, which the gravity terms
// give, the plane rises by f_z / (n_z·√(n_z² + f_z²)) along the heading and by l_z / √(n_z² + f_z²) to its left.
auto slope_from_gravity(const ImuReading& reading, double yaw) -> GroundSlope
{
  const double forward_up = -reading.longitudinal_gravity / standard_gravity;
  const double left_up = -reading.lateral_gravity / standard_gravity;
  const double normal_up = reading.normal_gravity / standard_gravity;
  const double tilt = std::hypot(normal_up, forward_up);
  const double along = forward_up / (normal_up * tilt);
  const double across = left_up / tilt;
  return { .east = along * std::cos(yaw) - across * std::sin(yaw),
    .north = along * std::sin(yaw) + across * std::cos(yaw) };
}

}// namespace control
