#include "control/local_map.hpp"

#include <cmath>
#include <optional>
#include <utility>
#include <vector>

namespace control {

namespace {
  // Whether the sensors gave every property of the ground, so that the prior counts for none.
  auto replaces_prior(const costmap::GroundSample& sensed) -> bool
  {
    return sensed.grade_east and sensed.grade_north and sensed.grip and sensed.drag;
  }
}// namespace

LocalMap::LocalMap(std::optional<GroundSensing> sensing,
  const SpeedProfileParams& vehicle,
  const costmap::Footprint& footprint,
  const LocalMapParams& params,
  costmap::Point place)
  : ground_{ std::make_shared<costmap::GroundMap>() },
    costmap_{ std::make_shared<costmap::Costmap>(
      costmap::GridGeometry::around(place, params.size, params.resolution), params.costmap, footprint) },
    learned_{ std::make_shared<costmap::LearnedGround>(
      costmap_->geometry().widened(costmap::lattice_range), footprint, params.learned) },
    trimmed_at_{ place }
{
  ground_->set_source("learned", costmap::learned_source(learned_), costmap::GroundSourceKind::learned);
  if (sensing) {
    sensed_ = std::make_shared<costmap::SensedGround>(std::move(sensing->sensor), sensing->range, learned_->geometry());
    (void)sensed_->sense(place, costmap_->geometry());
    ground_->set_source("sensed", costmap::sensed_source(sensed_), costmap::GroundSourceKind::sensed);
  }
  costmap_->set_layer("ground", ground_cost_layer(ground_, vehicle, params.ground));
  costmap_->rebuild();
}

void LocalMap::move_to(costmap::Point place)
{
  const auto before = costmap_->geometry();
  auto seen = sensed_ ? sensed_->sense(place, before.recentered(place)) : std::vector<costmap::Point>{};
  // The move samples the cells that come onto the window. The cells that stay need it when the vehicle saw them now.
  (void)costmap_->recenter(place);
  std::erase_if(seen, [&](costmap::Point center) { return not before.cell_at(center.x, center.y); });
  costmap_->rebuild(seen);
}

void LocalMap::take(std::shared_ptr<const costmap::GroundSnapshot> snapshot)
{
  const auto old = std::exchange(snapshot_, std::move(snapshot));
  const auto prior = costmap::prior_source(snapshot_);
  const auto earlier = costmap::earlier_drives_source(snapshot_);
  ground_->set_source("prior", prior);
  ground_->set_source("earlier drives", earlier, costmap::GroundSourceKind::learned);

  const costmap::GroundSource nothing = [](double, double) { return costmap::GroundSample{}; };
  const auto old_prior = old ? costmap::prior_source(old) : nothing;
  const auto old_earlier = old ? costmap::earlier_drives_source(old) : nothing;
  const auto& window = costmap_->geometry();
  std::vector<costmap::Point> changed;
  for (int row = 0; row < window.rows; ++row) {
    for (int column = 0; column < window.columns; ++column) {
      const auto center = window.center({ .column = column, .row = row });
      const auto differs = [&](const auto& first, const auto& second) {
        return first(center.x, center.y) != second(center.x, center.y);
      };
      const bool prior_counts = not sensed_ or not replaces_prior(sensed_->sample(center.x, center.y));
      if ((prior_counts and differs(old_prior, prior)) or differs(old_earlier, earlier)) { changed.push_back(center); }
    }
  }
  costmap_->rebuild(changed);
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
