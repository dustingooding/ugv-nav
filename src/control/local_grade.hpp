#pragma once

#include "control/terrain.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// A ClosedLoopSimulation control hook that keeps a TerrainAwareModel controller
// honest. Each control cycle it sets the controller's prediction terrain to a
// plane matching only the *current* local gradient — what an IMU measures as
// pitch and roll — and never the terrain map ahead. The vehicle anticipates the
// grade it is on, assumed to persist over the horizon, without knowing what is
// coming. `terrain_aware == false` predicts flat ground (pure reaction).
//
// Returns a callable `(Controller&, const Plant&, const VehicleState& measured)
// -> void`. The controller's model must expose `.terrain` (a Terrain) via
// model()/set_model(); the plant must expose terrain() and state().
template<typename Controller, typename Plant> auto local_grade_hook(bool terrain_aware)
{
  return [terrain_aware](Controller& controller, const Plant& plant, const VehicleState& /*measured*/) {
    auto model = controller.model();
    if (terrain_aware) {
      const auto& here = plant.state();
      const auto gradient = plant.terrain().gradient(here.x, here.y);
      // Only the local plane; never the sampled DEM, so the controller stays map-blind.
      model.terrain = Terrain{ .grade_east = gradient.east, .grade_north = gradient.north, .hills = {}, .samples = {} };
    } else {
      model.terrain = Terrain{};
    }
    controller.set_model(model);
  };
}

}// namespace control
