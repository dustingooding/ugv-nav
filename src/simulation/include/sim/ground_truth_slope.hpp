#pragma once

#include <cmath>

#include "control/state_estimate.hpp"
#include "control/terrain.hpp"
#include "control/vehicle_state.hpp"

namespace sim {

struct TrueSlope
{
  control::GroundSlope slope;
  control::SlopeTrend trend;
};

// The truth provider's slope of the ground at the true pose `at`, with no covariance:
// - the gradient of the terrain there, and
// - the rate at which the slope along the heading changes there, from the terrain 0.5 m ahead and 0.5 m behind. This
//   is the local curve of the ground, which the IMU pitch rate over the speed shows.
[[nodiscard]] inline auto ground_truth_slope(const control::Terrain& terrain, const control::VehicleState& at)
  -> TrueSlope
{
  constexpr double half_step = 0.5;// [m]
  const double along_x = half_step * std::cos(at.yaw);
  const double along_y = half_step * std::sin(at.yaw);
  const double change_per_meter = (terrain.slope_along(at.x + along_x, at.y + along_y, at.yaw)
                                    - terrain.slope_along(at.x - along_x, at.y - along_y, at.yaw))
                                  / (2.0 * half_step);
  const auto gradient = terrain.gradient(at.x, at.y);
  return { .slope = { .east = gradient.east, .north = gradient.north },
    .trend = { .change_per_meter = change_per_meter, .standard_deviation = 0.0 } };
}

}// namespace sim
