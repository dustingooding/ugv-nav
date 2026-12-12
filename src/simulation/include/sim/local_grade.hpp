#pragma once

#include <cmath>

#include "control/terrain.hpp"
#include "control/terrain_aware_model.hpp"
#include "control/vehicle_state.hpp"

namespace sim {

using control::GradeTrend;

// A ClosedLoopSimulation control hook. It gives a TerrainAwareModel controller only local measurements. At each control
// cycle it sets the prediction terrain of the controller:
// - a plane that matches the current local gradient (the pitch and roll that an IMU measures), and
// - with `follow_grade_trend`, the rate of change of the grade (the IMU pitch rate) over the horizon.
// It gives the controller no terrain map. With `terrain_aware == false`, the controller predicts flat ground.
//
// Returns a callable `(Controller&, const Plant&, const VehicleState& measured) -> void`. The model of the controller
// must have `.terrain` (a Terrain), through model()/set_model(). The plant must have terrain() and state().
template<typename Controller, typename Plant> auto local_grade_hook(bool terrain_aware, bool follow_grade_trend = true)
{
  return [terrain_aware, follow_grade_trend](Controller& controller, const Plant& plant, const VehicleState& /*measured*/) {
    auto model = controller.model();
    if (terrain_aware) {
      const auto& here = plant.state();
      const auto gradient = plant.terrain().gradient(here.x, here.y);
      // Only the local plane, and no sampled DEM, so the controller has no map.
      model.terrain = Terrain{ .grade_east = gradient.east, .grade_north = gradient.north, .hills = {}, .samples = {} };
      // The rate at which the grade along the heading changes here: the IMU pitch rate divided by the speed. This is
      // the local curve of the ground. The model follows it only while it moves the grade toward level, and only as far
      // as level. Over a crest the climb decreases toward level. Only a map can show how far a steeper grade continues.
      constexpr double half_step = 0.5;// [m]
      const double along_x = half_step * std::cos(here.yaw);
      const double along_y = half_step * std::sin(here.yaw);
      const double change_per_meter =
        (plant.terrain().slope_along(here.x + along_x, here.y + along_y, here.yaw)
          - plant.terrain().slope_along(here.x - along_x, here.y - along_y, here.yaw))
        / (2.0 * half_step);
      const double slope_here = plant.terrain().slope_along(here.x, here.y, here.yaw);
      const bool easing = change_per_meter * slope_here < 0.0;
      model.grade_trend = GradeTrend{};
      if (follow_grade_trend and easing) {
        model.grade_trend = GradeTrend{ .x = here.x,
          .y = here.y,
          .yaw = here.yaw,
          .change_per_meter = change_per_meter,
          .extent = std::abs(slope_here / change_per_meter) };
      }
    } else {
      model.terrain = Terrain{};
      model.grade_trend = GradeTrend{};
    }
    controller.set_model(model);
  };
}

}// namespace sim
