#include "control/local_map.hpp"

#include <cmath>
#include <optional>

namespace control {

namespace {
  // The cells around `place`, from the lattice of cells with a corner at the origin of `map`.
  auto window_around(costmap::Point place, const LocalMapParams& params) -> costmap::GridGeometry
  {
    const auto corner = [&](double middle) {
      return std::floor((middle - 0.5 * params.size) / params.resolution) * params.resolution;
    };
    const costmap::Point lower_left{ .x = corner(place.x), .y = corner(place.y) };
    return costmap::GridGeometry::covering(
      lower_left, { .x = lower_left.x + params.size, .y = lower_left.y + params.size }, params.resolution);
  }
}// namespace

LocalMap::LocalMap(const std::map<std::string, costmap::GroundSource>& sources,
  const SpeedProfileParams& vehicle,
  const costmap::Footprint& footprint,
  const LocalMapParams& params,
  costmap::Point place)
  : ground_{ std::make_shared<costmap::GroundMap>() },
    costmap_{ std::make_shared<costmap::Costmap>(window_around(place, params), params.costmap, footprint) },
    learned_{ std::make_shared<costmap::LearnedGround>(
      costmap_->geometry().widened(costmap::lattice_range), footprint, params.learned) },
    trimmed_at_{ place }
{
  for (const auto& [name, source] : sources) { ground_->set_source(name, source); }
  ground_->set_source("learned", costmap::learned_source(learned_), costmap::GroundSourceKind::learned);
  costmap_->set_layer("ground", ground_cost_layer(ground_, vehicle, params.ground));
  costmap_->rebuild();
}

void LocalMap::add_readings(std::span<const costmap::GroundReading> readings)
{
  std::optional<costmap::Area> changed;
  for (const auto& reading : readings) {
    const auto area = learned_->add(reading, *ground_);
    if (area) { changed = changed ? costmap::join(*changed, *area) : *area; }
  }
  if (changed) { costmap_->rebuild(changed->lower_left, changed->upper_right); }
  if (readings.empty()) { return; }

  const auto& pose = readings.back().pose;
  if (std::hypot(pose.x - trimmed_at_.x, pose.y - trimmed_at_.y) > 0.2 * memory) {
    trimmed_at_ = { .x = pose.x, .y = pose.y };
    learned_->forget_beyond(trimmed_at_, memory);
  }
}

}// namespace control
