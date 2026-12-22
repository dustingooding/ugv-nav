#include "control/local_ground.hpp"

#include <cmath>

namespace control {

auto local_ground(const StateEstimate& estimate, const LocalGroundOptions& options) -> LocalGround
{
  LocalGround ground;
  if (not options.terrain_aware or not estimate.slope) { return ground; }
  const auto& slope = *estimate.slope;
  ground.terrain = Terrain{ .grade_east = slope.east, .grade_north = slope.north, .hills = {}, .samples = {} };
  if (not options.follow_grade_trend or not estimate.slope_trend) { return ground; }
  const auto& trend = *estimate.slope_trend;
  const auto& here = estimate.state;
  const double slope_here = slope.along(here.yaw);
  const bool easing = trend.change_per_meter * slope_here < 0.0;
  const bool significant = std::abs(trend.change_per_meter) > trend.standard_deviation;
  if (easing and significant) {
    ground.grade_trend = GradeTrend{ .x = here.x,
      .y = here.y,
      .yaw = here.yaw,
      .change_per_meter = trend.change_per_meter,
      .extent = std::abs(slope_here / trend.change_per_meter) };
  }
  return ground;
}

}// namespace control
