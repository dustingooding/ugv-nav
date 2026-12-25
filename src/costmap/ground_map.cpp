#include "costmap/ground_map.hpp"

#include <algorithm>
#include <ranges>
#include <utility>
#include <vector>

namespace costmap {

namespace {
  // The fused estimate of one property, or `neutral` when no source knows it.
  auto fused_or(const std::vector<Estimate>& estimates, Estimate neutral) -> Estimate
  {
    const auto fused = fuse(estimates);
    return fused.confidence > 0.0 ? fused : neutral;
  }

  void collect(std::vector<Estimate>& estimates, const std::optional<Estimate>& estimate)
  {
    if (estimate) { estimates.push_back(*estimate); }
  }
}// namespace

void GroundMap::set_source(const std::string& name, GroundSource source, GroundSourceKind kind)
{
  sources_[name] = { .sample = std::move(source), .kind = kind };
}

void GroundMap::remove_source(const std::string& name) { sources_.erase(name); }

auto GroundMap::at(double x, double y) const -> GroundEstimate { return fused(x, y, true); }

auto GroundMap::for_passability(double x, double y) const -> GroundEstimate
{
  auto ground = fused(x, y, false);
  const auto known = fused(x, y, true);
  ground.grip.value = std::max(ground.grip.value, known.grip.value);
  ground.drag.value = std::min(ground.drag.value, known.drag.value);
  return ground;
}

auto GroundMap::fused(double x, double y, bool with_learned) const -> GroundEstimate
{
  std::vector<Estimate> grade_east;
  std::vector<Estimate> grade_north;
  std::vector<Estimate> grip;
  std::vector<Estimate> drag;
  for (const auto& source : sources_ | std::views::values) {
    if (source.kind == GroundSourceKind::learned and not with_learned) { continue; }
    const auto sample = source.sample(x, y);
    collect(grade_east, sample.grade_east);
    collect(grade_north, sample.grade_north);
    collect(grip, sample.grip);
    collect(drag, sample.drag);
  }
  const GroundEstimate neutral;
  return { .grade_east = fused_or(grade_east, neutral.grade_east),
    .grade_north = fused_or(grade_north, neutral.grade_north),
    .grip = fused_or(grip, neutral.grip),
    .drag = fused_or(drag, neutral.drag) };
}

auto passability_map(std::shared_ptr<const GroundMap> map) -> std::shared_ptr<const GroundMap>
{
  auto passable = std::make_shared<GroundMap>();
  passable->set_source("passability", [map = std::move(map)](double x, double y) {
    const auto ground = map->for_passability(x, y);
    return GroundSample{ .grade_east = ground.grade_east,
      .grade_north = ground.grade_north,
      .grip = ground.grip,
      .drag = ground.drag };
  });
  return passable;
}

}// namespace costmap
