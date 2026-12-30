#pragma once

#include "assured/estimates.hpp"
#include "control/state_estimate.hpp"

namespace control {

// The parts of an estimate that the proven rules read.
inline auto to_assured(const StateEstimate& estimate) -> assured::Estimate
{
  const auto status = [](EstimateStatus value) { return static_cast<std::uint64_t>(value); };
  return { .present = 1,
    .valid_at = estimate.valid_at,
    .x = estimate.state.x,
    .y = estimate.state.y,
    .yaw = estimate.state.yaw,
    .speed = estimate.state.speed,
    .odom_x = estimate.odom_to_map.translation.x(),
    .odom_y = estimate.odom_to_map.translation.y(),
    .odom_yaw = estimate.odom_to_map.rotation,
    .x_variance = estimate.pose_covariance(0, 0),
    .y_variance = estimate.pose_covariance(1, 1),
    .covariance = estimate.pose_covariance(0, 1),
    .statuses = { .position = status(estimate.status.position),
      .heading = status(estimate.status.heading),
      .speed = status(estimate.status.speed) } };
}

}// namespace control
