#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "costmap/estimate.hpp"

namespace costmap {

// What one source knows of the ground at a point. A source gives only the properties that it measures or infers.
// - grade_east, grade_north: dh/dx and dh/dy of the terrain (rise over run).
// - grip: the multiplier on the vehicle's traction μ (< 1 slick).
// - drag: the multiplier on the vehicle's rolling resistance (> 1 sticky).
struct GroundSample
{
  std::optional<Estimate> grade_east{};
  std::optional<Estimate> grade_north{};
  std::optional<Estimate> grip{};
  std::optional<Estimate> drag{};

  auto operator==(const GroundSample&) const -> bool = default;
};

// The fused ground properties at a point. A property that no source knows has confidence zero and its neutral value:
// level ground, nominal grip and nominal drag.
struct GroundEstimate
{
  Estimate grade_east{};
  Estimate grade_north{};
  Estimate grip{ .value = 1.0, .confidence = 0.0 };
  Estimate drag{ .value = 1.0, .confidence = 0.0 };

  auto operator==(const GroundEstimate&) const -> bool = default;
};

// The properties of `ground` that are known: those of a confidence above zero.
auto known_of(const GroundEstimate& ground) -> GroundSample;

// The ground that a vehicle found at a point: only the properties that it knows by itself.
// - sensed: what its sensors measured, without what it learned.
// - with_learned: for each property that it learned, the estimate over all sources (see GroundMap::at).
struct FoundSample
{
  GroundSample sensed{};
  GroundSample with_learned{};

  auto operator==(const FoundSample&) const -> bool = default;
};

// A source samples its field at a point in `map`: for example the terrain, the surface, or what the vehicle learned.
using GroundSource = std::function<GroundSample(double x, double y)>;

// How a source knows the ground.
// - stated: a map states it, from before the drive.
// - sensed: a sensor on the vehicle measured it. For each property that it gives, it replaces the stated ground.
// - learned: the vehicle learned it from its tires. It can make the ground expensive, but not impassable (see
//   GroundMap::for_passability): a sliding tire gives less than the grip of the ground.
enum class GroundSourceKind { stated, sensed, learned };

// The ground data of the traversability map: named sources, each property fused over the sources that give it (see
// fuse), without the stated ones where a sensed one gives it. The sources are fields, sampled on demand.
class GroundMap
{
public:
  // Adds a source, or replaces the source of that name.
  void set_source(const std::string& name, GroundSource source, GroundSourceKind kind = GroundSourceKind::stated);
  void remove_source(const std::string& name);

  // Each property fused over all sources.
  [[nodiscard]] auto at(double x, double y) const -> GroundEstimate;
  // Each property fused over the stated and the sensed sources.
  [[nodiscard]] auto without_learned(double x, double y) const -> GroundEstimate { return fused(x, y, false); }
  // The ground that the vehicle found, without the properties that only a map states.
  [[nodiscard]] auto found_at(double x, double y) const -> FoundSample;
  // The ground on which to judge whether the vehicle can pass: each property as at() gives it where the learned sources
  // make it better, and as without_learned() gives it where they make it worse. The confidence is that of
  // without_learned(), because a judgment that the vehicle cannot pass stands on it alone.
  [[nodiscard]] auto for_passability(double x, double y) const -> GroundEstimate;

private:
  struct Source
  {
    GroundSource sample;
    GroundSourceKind kind{ GroundSourceKind::stated };
  };

  struct SampleOfKind
  {
    GroundSample sample;
    GroundSourceKind kind;
  };

  [[nodiscard]] auto samples_at(double x, double y, bool with_learned) const -> std::vector<SampleOfKind>;
  [[nodiscard]] static auto fused_property(const std::vector<SampleOfKind>& samples,
    std::optional<Estimate> GroundSample::* property,
    Estimate neutral) -> Estimate;
  [[nodiscard]] auto fused(double x, double y, bool with_learned) const -> GroundEstimate;

  std::map<std::string, Source, std::less<>> sources_;
};

// A ground map whose ground is that of `map` for a judgment of passability.
auto passability_map(std::shared_ptr<const GroundMap> map) -> std::shared_ptr<const GroundMap>;

}// namespace costmap
