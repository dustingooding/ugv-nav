#include "control/local_map.hpp"

#include <cmath>
#include <optional>
#include <utility>
#include <vector>

#include "control/ground_in_frame.hpp"

namespace control {

namespace {
  // The costmap parameters, with the cost of ground that is unknown to this vehicle.
  auto cost_params(const SpeedProfileParams& vehicle, const LocalMapParams& params) -> costmap::CostmapParams
  {
    auto costs = params.costmap;
    costs.unknown_cost = unknown_ground_cost(vehicle, params.ground, params.learned);
    return costs;
  }

  // Whether the sensors gave every property of the ground, so that the prior counts for none.
  auto replaces_prior(const costmap::GroundSample& sensed) -> bool
  {
    return sensed.grade_east and sensed.grade_north and sensed.grip and sensed.drag;
  }

  // `source`, which is in `map`, as a source in `odom`.
  auto in_odom(costmap::GroundSource source, const FrameTransform& odom_to_map) -> costmap::GroundSource
  {
    return [source = std::move(source), odom_to_map](double x, double y) {
      return sample_in_frame(source, odom_to_map, { .x = x, .y = y });
    };
  }

  struct SnapshotSources
  {
    costmap::GroundSource prior;
    costmap::GroundSource earlier_drives;
  };

  auto sources_of(const std::shared_ptr<const costmap::GroundSnapshot>& snapshot, const FrameTransform& odom_to_map)
    -> SnapshotSources
  {
    if (not snapshot) {
      const auto nothing = [](double, double) { return costmap::GroundSample{}; };
      return { .prior = nothing, .earlier_drives = nothing };
    }
    return { .prior = in_odom(costmap::prior_source(snapshot), odom_to_map),
      .earlier_drives = in_odom(costmap::earlier_drives_source(snapshot), odom_to_map) };
  }
}// namespace

LocalMap::LocalMap(std::optional<GroundSensing> sensing,
  const SpeedProfileParams& vehicle,
  const costmap::Footprint& footprint,
  const LocalMapParams& params,
  costmap::Point place)
  : ground_{ std::make_shared<costmap::GroundMap>() },
    costmap_{ std::make_shared<costmap::Costmap>(
      costmap::GridGeometry::around(place, params.size, params.resolution), cost_params(vehicle, params), footprint) },
    heading_surcharge_{ control::heading_surcharge(ground_, vehicle, params.ground, params.learned) },
    learned_{ std::make_shared<costmap::LearnedGround>(
      costmap_->geometry().widened(costmap::lattice_range), footprint, params.learned) },
    trimmed_at_{ place }
{
  ground_->set_source("learned", costmap::learned_source(learned_), costmap::GroundSourceKind::learned);
  if (sensing) {
    sensed_ = std::make_shared<costmap::SensedGround>(std::move(sensing->sensor), sensing->range, learned_->geometry());
    ground_->set_source("sensed", costmap::sensed_source(sensed_), costmap::GroundSourceKind::sensed);
  }
  costmap_->set_layer("ground", ground_cost_layer(ground_, vehicle, params.ground, params.learned));
  costmap_->rebuild();
}

void LocalMap::move_to(costmap::Point place, const FrameTransform& odom_to_map)
{
  if (odom_to_map != odom_to_map_) { use_snapshot(snapshot_, odom_to_map); }
  const auto before = costmap_->geometry();
  auto seen = sensed_ ? sensed_->sense(place, before.recentered(place)) : std::vector<costmap::Point>{};
  // The move samples the cells that come onto the window. The cells that stay need it when the vehicle saw them now.
  (void)costmap_->recenter(place);
  std::erase_if(seen, [&](costmap::Point center) { return not before.cell_at(center.x, center.y); });
  costmap_->rebuild(seen);
}

void LocalMap::set_travel_direction(TravelDirection direction)
{
  if (direction == direction_) { return; }
  direction_ = direction;
  costmap_->turn_footprint();
}

void LocalMap::start_odom()
{
  if (odom_to_map_ == FrameTransform{}) { return; }
  learned_->forget();
  if (sensed_) { sensed_->forget(); }
  costmap_->rebuild();
}

void LocalMap::take(std::shared_ptr<const costmap::GroundSnapshot> snapshot)
{
  use_snapshot(std::move(snapshot), odom_to_map_);
}

void LocalMap::use_snapshot(std::shared_ptr<const costmap::GroundSnapshot> snapshot, const FrameTransform& odom_to_map)
{
  const auto [old_prior, old_earlier] = sources_of(snapshot_, odom_to_map_);
  const auto [prior, earlier] = sources_of(snapshot, odom_to_map);
  snapshot_ = std::move(snapshot);
  odom_to_map_ = odom_to_map;
  ground_->set_source("prior", prior);
  ground_->set_source("earlier drives", earlier, costmap::GroundSourceKind::learned);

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
