#pragma once

#include <concepts>

#include "control/state_estimate.hpp"
#include "control/terrain.hpp"
#include "control/terrain_aware_model.hpp"

namespace control {

struct LocalGroundOptions
{
  bool terrain_aware{ true };// false: the controller predicts level ground
  bool follow_grade_trend{ true };
};

// The ground that the controller predicts over its horizon. It comes from the estimate only: the controller has no
// terrain map.
struct LocalGround
{
  Terrain terrain;// the plane of the estimated slope, with no hills and no samples
  GradeTrend grade_trend;
};

// The local ground of an estimate:
// - The plane of the estimated slope. An estimate without a slope gives level ground.
// - With `follow_grade_trend`, the trend of the slope along the heading, from the estimated pose. The model follows it
//   only while it moves the slope toward level, and only as far as level: over a crest the climb decreases toward
//   level, and only a map can show how far a steeper slope continues. A trend that is not larger than its standard
//   deviation is not followed.
auto local_ground(const StateEstimate& estimate, const LocalGroundOptions& options) -> LocalGround;

// A controller whose prediction model has a ground: `.terrain` and `.grade_trend`, through model()/set_model().
template<typename Controller>
concept PredictsOnGround = requires(Controller controller) {
  controller.set_model(controller.model());
  { controller.model().terrain } -> std::convertible_to<Terrain>;
  { controller.model().grade_trend } -> std::convertible_to<GradeTrend>;
};

template<PredictsOnGround Controller> void set_local_ground_of(Controller& controller, const LocalGround& ground)
{
  auto model = controller.model();
  model.terrain = ground.terrain;
  model.grade_trend = ground.grade_trend;
  controller.set_model(model);
}

}// namespace control
