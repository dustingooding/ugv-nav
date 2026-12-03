#pragma once

#include <cmath>

#include "control/terrain.hpp"
#include "control/terrain_aware_model.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// A ClosedLoopSimulation control hook that keeps a TerrainAwareModel controller
// honest. Each control cycle it sets the controller's prediction terrain to a
// plane matching only the *current* local gradient — what an IMU measures as
// pitch and roll — and never the terrain map ahead, and the rate the grade is
// changing as the IMU's pitch rate shows it, extrapolated over the horizon
// (`follow_grade_trend`), without knowing what is coming. `terrain_aware == false` predicts flat ground (pure reaction).
//
// Returns a callable `(Controller&, const Plant&, const VehicleState& measured)
// -> void`. The controller's model must expose `.terrain` (a Terrain) via
// model()/set_model(); the plant must expose terrain() and state().
template<typename Controller, typename Plant> auto local_grade_hook(bool terrain_aware, bool follow_grade_trend = true)
{
  return [terrain_aware, follow_grade_trend](Controller& controller, const Plant& plant, const VehicleState& /*measured*/) {
    auto model = controller.model();
    if (terrain_aware) {
      const auto& here = plant.state();
      const auto gradient = plant.terrain().gradient(here.x, here.y);
      // Only the local plane; never the sampled DEM, so the controller stays map-blind.
      model.terrain = Terrain{ .grade_east = gradient.east, .grade_north = gradient.north, .hills = {}, .samples = {} };
      // How the grade along the heading is changing right here, as the IMU's pitch rate over the speed shows it: the
      // ground's local curve. Followed only while it eases the grade toward level, and only as far as level: over a
      // crest the climb eases off, but how far a steepening grade goes on, only a map could say.
      constexpr double half_step = 0.5;// [m]
      const double along_x = half_step * std::cos(here.yaw);
      const double along_y = half_step * std::sin(here.yaw);
      const double change_per_metre =
        (plant.terrain().slope_along(here.x + along_x, here.y + along_y, here.yaw)
          - plant.terrain().slope_along(here.x - along_x, here.y - along_y, here.yaw))
        / (2.0 * half_step);
      const double slope_here = plant.terrain().slope_along(here.x, here.y, here.yaw);
      const bool easing = change_per_metre * slope_here < 0.0;
      model.grade_trend = GradeTrend{};
      if (follow_grade_trend and easing) {
        model.grade_trend = GradeTrend{ .x = here.x,
          .y = here.y,
          .yaw = here.yaw,
          .change_per_metre = change_per_metre,
          .extent = std::abs(slope_here / change_per_metre) };
      }
    } else {
      model.terrain = Terrain{};
      model.grade_trend = GradeTrend{};
    }
    controller.set_model(model);
  };
}

}// namespace control
