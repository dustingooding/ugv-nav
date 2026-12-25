#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <unordered_map>

#include "costmap/costmap.hpp"
#include "costmap/footprint.hpp"
#include "costmap/ground_map.hpp"
#include "costmap/grid.hpp"

namespace costmap {

enum class GroundProperty { grip, drag };

// What the vehicle measured of the ground under it, at one place. It is a message: plain data that the control side
// sends to the planner.
// - sequence: the number of the stretch of the drive where the vehicle measured it. Consecutive numbers are one pass.
// - pose: of base_link when the vehicle measured it.
// - position_tolerance: the standard deviation of the position [m].
// - value: a multiplier of the vehicle's own grip or rolling resistance, as GroundSample has it.
// - tolerance: the standard deviation of the value.
// - least: the value is a least value. The ground has at least this grip (or drag), and maybe more.
struct GroundReading
{
  std::uint64_t sequence{};
  Pose pose{};
  double position_tolerance{};
  GroundProperty property{ GroundProperty::grip };
  double value{};
  double tolerance{};
  bool least{};

  auto operator==(const GroundReading&) const -> bool = default;
};

struct LearnedGroundParams
{
  // The standard deviation of a reading that gives even odds (confidence 0.5). The confidence of a spread σ is
  // spread² / (spread² + σ²), so the odds are spread² / σ² and the fusion of estimates by their odds (see fuse) weights
  // them by the inverse of their variance.
  double grip_spread{ 0.2 };
  double drag_spread{ 0.5 };
  // A cell gets a reading only when the chance that it is under the outline is at least this.
  double least_presence{ 0.05 };

  auto operator==(const LearnedGroundParams&) const -> bool = default;
};

// An area of the `map` frame [m].
struct Area
{
  Point lower_left;
  Point upper_right;
};

// The smallest area that holds both.
auto join(const Area& first, const Area& second) -> Area;

// [m] How far a lattice of cells reaches around a map, so that it holds all that a vehicle learns or senses on a route
// (see GridGeometry::widened). A cell takes memory only when something is known of it.
inline constexpr double lattice_range{ 1.0e6 };

// What the vehicle learned of the ground, on a grid: a source for the ground map.
// - A reading goes to the cells under the outline at its pose. With a position tolerance, the confidence in a cell is
//   multiplied by the chance that the cell is under the outline.
// - In one pass over a cell (readings of consecutive sequence numbers), only the best reading counts: the one of the
//   most confidence. Many readings of the same ground in one pass are not independent.
// - The passes over a cell fuse by the inverse of their variance.
// - A least value applies only where the ground map's value is below it, as a reading of that value.
class LearnedGround
{
public:
  LearnedGround(GridGeometry geometry, Footprint footprint, LearnedGroundParams params);

  // Adds a reading. `map` gives the ground that a least value is compared with. Returns the area of the cells that
  // changed, or nothing when no cell changed.
  auto add(const GroundReading& reading, const GroundMap& map) -> std::optional<Area>;
  // Forgets the cells farther than `distance` [m] from `place`.
  void forget_beyond(Point place, double distance);
  // What the vehicle learned at (x, y): only the properties that it measured there.
  [[nodiscard]] auto sample(double x, double y) const -> GroundSample;

  [[nodiscard]] auto geometry() const -> const GridGeometry& { return geometry_; }
  // The cell of the least learned grip among those learned with at least `confidence`, and that grip. Empty when there
  // is none.
  struct LeastGrip
  {
    Point center;
    Estimate grip;
  };
  [[nodiscard]] auto least_grip(double confidence) const -> std::optional<LeastGrip>;

private:
  // The readings of one property in one cell, as information (the sum of 1 / σ²) and the information-weighted sum of
  // the values.
  struct PropertyCell
  {
    double information{};// of the passes before the pass in progress
    double weighted{};
    double pass_information{};// of the best reading in the pass in progress
    double pass_value{};
    std::uint64_t last_sequence{};
  };

  void add_to_cell(PropertyCell& cell, std::uint64_t sequence, double value, double information);
  [[nodiscard]] auto center_of(std::size_t index) const -> Point;
  [[nodiscard]] auto spread_of(GroundProperty property) const -> double;
  [[nodiscard]] auto estimate_of(const std::unordered_map<std::size_t, PropertyCell>& cells,
    std::size_t index,
    GroundProperty property) const -> std::optional<Estimate>;

  GridGeometry geometry_;
  Footprint footprint_;
  LearnedGroundParams params_;
  std::unordered_map<std::size_t, PropertyCell> grip_;
  std::unordered_map<std::size_t, PropertyCell> drag_;
};

// A source for the ground map that reads `learned` each time it is sampled.
auto learned_source(std::shared_ptr<const LearnedGround> learned) -> GroundSource;

}// namespace costmap
