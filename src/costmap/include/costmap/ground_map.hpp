#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>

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
};

// The fused ground properties at a point. A property that no source knows has confidence zero and its neutral value:
// level ground, nominal grip and nominal drag.
struct GroundEstimate
{
  Estimate grade_east{};
  Estimate grade_north{};
  Estimate grip{ .value = 1.0, .confidence = 0.0 };
  Estimate drag{ .value = 1.0, .confidence = 0.0 };
};

// A source samples its field at a point in `map`: for example the terrain, the surface, or what the vehicle learned.
using GroundSource = std::function<GroundSample(double x, double y)>;

// How a source knows the ground. What the vehicle learned from its tires can make the ground expensive, but not
// impassable (see GroundMap::for_passability): a sliding tire gives less than the grip of the ground.
enum class GroundSourceKind { stated, learned };

// The ground data of the traversability map: named sources, each property fused over the sources that give it (see
// fuse). The sources are fields, sampled on demand.
class GroundMap
{
public:
  // Adds a source, or replaces the source of that name.
  void set_source(const std::string& name, GroundSource source, GroundSourceKind kind = GroundSourceKind::stated);
  void remove_source(const std::string& name);

  // Each property fused over all sources.
  [[nodiscard]] auto at(double x, double y) const -> GroundEstimate;
  // The ground on which to judge whether the vehicle can pass: each property as at() gives it where the learned sources
  // make it better, and as the stated sources give it where they make it worse. The confidence is that of the stated
  // sources, because a judgment that the vehicle cannot pass stands on them alone.
  [[nodiscard]] auto for_passability(double x, double y) const -> GroundEstimate;

private:
  struct Source
  {
    GroundSource sample;
    GroundSourceKind kind{ GroundSourceKind::stated };
  };

  [[nodiscard]] auto fused(double x, double y, bool with_learned) const -> GroundEstimate;

  std::map<std::string, Source, std::less<>> sources_;
};

// A ground map whose ground is that of `map` for a judgment of passability.
auto passability_map(std::shared_ptr<const GroundMap> map) -> std::shared_ptr<const GroundMap>;

}// namespace costmap
