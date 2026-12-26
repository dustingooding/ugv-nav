#pragma once

#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

#include "costmap/grid.hpp"
#include "costmap/ground_map.hpp"

namespace costmap {

// What the sensors of the vehicle saw of the ground around it, on a grid: a source for the ground map.
// - A sensor sees the cells with their centers within its range of the vehicle.
// - A cell that the vehicle saw stays known, as it was then, while it is on the window of the local map.
class SensedGround
{
public:
  // `sensor` gives what the sensors measure of the ground at a point, when it is within `range` [m]. The cells are those
  // of `lattice`.
  SensedGround(GroundMap sensor, double range, GridGeometry lattice);

  // Senses from `vehicle` the cells of `window`, a part of the lattice, and forgets the cells off it. Returns the
  // centers of the cells that were not known before.
  auto sense(Point vehicle, const GridGeometry& window) -> std::vector<Point>;
  // Forgets every cell.
  void forget();
  [[nodiscard]] auto sample(double x, double y) const -> GroundSample;

private:
  struct Sensed
  {
    Point vehicle;
    GridGeometry window;
  };

  void forget_off(const GridGeometry& window);
  // Whether the last sense() saw the cell at `center`.
  [[nodiscard]] auto seen_last(Point center) const -> bool;

  GroundMap sensor_;
  double range_;
  GridGeometry lattice_;
  std::unordered_map<std::size_t, GroundSample> cells_;
  std::optional<Sensed> last_;// where the vehicle last sensed
};

// A source for the ground map that reads `sensed` each time it is sampled.
auto sensed_source(std::shared_ptr<const SensedGround> sensed) -> GroundSource;

}// namespace costmap
