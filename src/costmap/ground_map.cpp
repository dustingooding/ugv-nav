#include "costmap/ground_map.hpp"

#include <algorithm>
#include <iterator>
#include <ranges>
#include <utility>
#include <vector>

namespace costmap {

namespace {
  auto known(const Estimate& estimate) -> std::optional<Estimate>
  {
    return estimate.confidence > 0.0 ? std::optional{ estimate } : std::nullopt;
  }
}// namespace

auto known_of(const GroundEstimate& ground) -> GroundSample
{
  return { .grade_east = known(ground.grade_east),
    .grade_north = known(ground.grade_north),
    .grip = known(ground.grip),
    .drag = known(ground.drag) };
}

void GroundMap::set_source(const std::string& name, GroundSource source, GroundSourceKind kind)
{
  sources_[name] = { .sample = std::move(source), .kind = kind };
}

void GroundMap::remove_source(const std::string& name) { sources_.erase(name); }

auto GroundMap::samples_at(double x, double y, bool with_learned) const -> std::vector<SampleOfKind>
{
  std::vector<SampleOfKind> samples;
  samples.reserve(sources_.size());
  for (const auto& source : sources_ | std::views::values) {
    if (source.kind == GroundSourceKind::learned and not with_learned) { continue; }
    samples.push_back({ .sample = source.sample(x, y), .kind = source.kind });
  }
  return samples;
}

// The estimate of one property, or `neutral` when no source knows it.
auto GroundMap::fused_property(const std::vector<SampleOfKind>& samples,
  std::optional<Estimate> GroundSample::* property,
  Estimate neutral) -> Estimate
{
  const bool sensed = std::ranges::any_of(samples, [&](const auto& item) {
    return item.kind == GroundSourceKind::sensed and (item.sample.*property).value_or(Estimate{}).confidence > 0.0;
  });
  std::vector<Estimate> estimates;
  for (const auto& item : samples) {
    const auto& estimate = item.sample.*property;
    const bool replaced = sensed and item.kind == GroundSourceKind::stated;
    if (estimate and not replaced) { estimates.push_back(*estimate); }
  }
  const auto fused = fuse(estimates);
  return fused.confidence > 0.0 ? fused : neutral;
}

auto GroundMap::found_at(double x, double y) const -> FoundSample
{
  const auto samples = samples_at(x, y, true);
  std::vector<SampleOfKind> not_learned;
  std::ranges::copy_if(samples, std::back_inserter(not_learned), [](const auto& item) {
    return item.kind != GroundSourceKind::learned;
  });
  // The estimate of a property over `from`, when a source of `kind` knows it.
  const auto known_by = [](GroundSourceKind kind, const std::vector<SampleOfKind>& from) {
    const auto estimate = [&](std::optional<Estimate> GroundSample::* property) -> std::optional<Estimate> {
      const bool knows = std::ranges::any_of(from, [&](const auto& item) {
        return item.kind == kind and (item.sample.*property).value_or(Estimate{}).confidence > 0.0;
      });
      return knows ? std::optional{ fused_property(from, property, {}) } : std::nullopt;
    };
    return GroundSample{ .grade_east = estimate(&GroundSample::grade_east),
      .grade_north = estimate(&GroundSample::grade_north),
      .grip = estimate(&GroundSample::grip),
      .drag = estimate(&GroundSample::drag) };
  };
  return { .sensed = known_by(GroundSourceKind::sensed, not_learned),
    .with_learned = known_by(GroundSourceKind::learned, samples) };
}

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
  const auto samples = samples_at(x, y, with_learned);
  const GroundEstimate neutral;
  return { .grade_east = fused_property(samples, &GroundSample::grade_east, neutral.grade_east),
    .grade_north = fused_property(samples, &GroundSample::grade_north, neutral.grade_north),
    .grip = fused_property(samples, &GroundSample::grip, neutral.grip),
    .drag = fused_property(samples, &GroundSample::drag, neutral.drag) };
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
