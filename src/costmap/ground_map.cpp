#include "costmap/ground_map.hpp"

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

void GroundMap::set_source(const std::string& name, GroundSource source) { sources_[name] = std::move(source); }

void GroundMap::remove_source(const std::string& name) { sources_.erase(name); }

auto GroundMap::at(double x, double y) const -> GroundEstimate
{
  std::vector<Estimate> grade_east;
  std::vector<Estimate> grade_north;
  std::vector<Estimate> grip;
  std::vector<Estimate> drag;
  for (const auto& source : sources_ | std::views::values) {
    const auto sample = source(x, y);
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

}// namespace costmap
