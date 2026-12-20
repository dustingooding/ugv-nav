#pragma once

#include <functional>
#include <map>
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

// The ground data of the traversability map: named sources, each property fused over the sources that give it (see
// fuse). The sources are fields, sampled on demand.
class GroundMap
{
public:
  // Adds a source, or replaces the source of that name.
  void set_source(const std::string& name, GroundSource source);
  void remove_source(const std::string& name);

  [[nodiscard]] auto at(double x, double y) const -> GroundEstimate;

private:
  std::map<std::string, GroundSource, std::less<>> sources_;
};

}// namespace costmap
