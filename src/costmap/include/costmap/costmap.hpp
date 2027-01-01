#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "costmap/estimate.hpp"
#include "costmap/footprint.hpp"
#include "costmap/grid.hpp"
#include "costmap/tile_grid.hpp"

namespace costmap {

// The cost values of nav2 costmap_2d.
inline constexpr std::uint8_t free_space = 0;
inline constexpr std::uint8_t max_graded = 252;// the most expensive cell that the vehicle can still enter
inline constexpr std::uint8_t inscribed = 253;// the vehicle's inscribed circle about base_link reaches a lethal cell
inline constexpr std::uint8_t lethal = 254;// never enter
inline constexpr std::uint8_t no_information = 255;// no layer knows the cell

// A cost layer gives the cost of the cell at `center`: a value from free_space to lethal, with its confidence. A layer
// that knows nothing of the cell gives confidence zero.
using CostLayer = std::function<Estimate(Point center)>;

// The least cost of the cell at `center`, from a rule and not from what is known of the ground: for example a zone that
// the operator declares. free_space: the rule says nothing of the cell.
using CostFloor = std::function<double(Point center)>;

// A pose of base_link in `map`: x east, y north [m], yaw counterclockwise from east [rad].
struct Pose
{
  double x{};
  double y{};
  double yaw{};
};

// The cost of the ground under the footprint along a sequence of poses.
struct PathCost
{
  double length{};// [m] along the poses
  double highest{};// the highest footprint cost
  double mean{};// the footprint cost, averaged over the length
  std::optional<double> first_lethal{};// [m] along the poses, where the footprint first covers a lethal cell
};

struct CostmapParams
{
  // The cost of a cell that no layer knows.
  double unknown_cost{ 64.0 };
  // [m] Inflation reaches this far past the footprint's circumscribed radius.
  double inflation_margin{ 0.5 };
  // [1/m] Past the inscribed radius, the inflated cost falls as max_graded · exp(−factor · (d − inscribed radius)).
  double cost_scaling_factor{ 3.0 };
  // A lethal layer of this confidence or more makes the cell lethal, unless a layer of more confidence gives another
  // cost.
  double lethal_confidence{ 0.9 };

  auto operator==(const CostmapParams&) const -> bool = default;
};

// A layered costmap over a grid, as nav2 costmap_2d, with a confidence for each cell.
// - Each cell's layers fuse by confidence (see fuse). The confidence of the cell does not change its cost.
// - A cell is lethal when a layer gives it the lethal cost with at least lethal_confidence, and no layer of more
//   confidence gives another cost. With a lethal cost of less confidence, the cell is very expensive (at most
//   max_graded), not forbidden.
// - For each cell, the map also knows whether it is called lethal: a layer gives the lethal cost with any confidence
//   above zero, and no layer of more confidence gives another cost (see called_lethal).
// - A cost floor raises the cells below it, with confidence 1. No layer of any confidence lowers them again.
// - Inflation: around each lethal cell, cells within the footprint's inscribed radius get the inscribed cost, and cells
//   out to the inflation radius get a cost that falls with distance. A cell keeps the higher of its own and the
//   inflated cost.
// - The map can hold a part of its grid only (see cover). A cell that it does not hold has the inscribed cost with
//   confidence zero: nobody knows it, and the vehicle does not go there.
class Costmap
{
public:
  Costmap(GridGeometry geometry, CostmapParams params, Footprint footprint = {});

  // Adds a layer, or replaces the layer of that name. The cells change at the next rebuild.
  void set_layer(const std::string& name, CostLayer layer);
  void remove_layer(const std::string& name);
  // Adds a cost floor, or replaces the floor of that name. The cells change at the next rebuild.
  void set_floor(const std::string& name, CostFloor floor);
  void remove_floor(const std::string& name);

  // Samples the layers again in all cells. With more than one worker, that many threads call the layers and the floors
  // at the same time.
  void rebuild(int workers = 1);
  // Samples the layers again in the cells that the area touches, and inflates again around them.
  void rebuild(Point lower_left, Point upper_right);
  // Samples the layers again in the cells at `points`, and inflates again.
  void rebuild(std::span<const Point> points);

  // Moves the grid by whole cells so that its middle is as near to `center` as the cells allow (a rolling window). The
  // cells that stay keep their cost. The layers are sampled only in the new cells. False when the grid does not move.
  auto recenter(Point center) -> bool;
  // Moves to another area of the same lattice of cells: `geometry` has the same resolution, and its origin is a whole
  // number of cells away. The map then holds the cells that `holds` accepts. The cells that stay keep their cost. The
  // layers are sampled only in the new cells.
  void cover(const GridGeometry& geometry, const AreaFilter& holds = {}, int workers = 1);
  // Whether the map holds this cell of the grid or of the lattice around it.
  [[nodiscard]] auto holds(Cell cell) const -> bool;
  [[nodiscard]] auto cells_held() const -> std::size_t;
  // The filter of the area that the map holds, for another grid of its geometry.
  [[nodiscard]] auto area_filter() const -> const AreaFilter& { return area_filter_; }
  // The inflated cost of the cell at (x, y), with the confidence of its layers. Empty outside the grid.
  [[nodiscard]] auto at(double x, double y) const -> std::optional<Estimate>;
  // The nav2 value of the cell at (x, y). no_information outside the grid or where no layer knows the cell.
  [[nodiscard]] auto nav2_value(double x, double y) const -> std::uint8_t;
  // The highest inflated cost under the footprint at `pose`: of the cells along the outline, the cells with their
  // centers inside it, and the cell of base_link. The confidence is that of the costliest cell. A cell off the grid
  // counts as unknown.
  [[nodiscard]] auto footprint_cost(const Pose& pose) const -> Estimate;
  // Whether the footprint at `pose` covers a cell that is called lethal, whatever the confidence. The cells are those
  // of footprint_cost. Inflation calls no cell lethal, and neither is a cell that the map does not hold.
  [[nodiscard]] auto called_lethal(const Pose& pose) const -> bool;
  // The footprint cost along `poses`, in order.
  [[nodiscard]] auto path_cost(std::span<const Pose> poses) const -> PathCost;
  // The nav2 values of all cells, row by row (see GridGeometry). With a `block` of more than one, a value is the
  // highest known value of block x block cells, and no_information when none of them is known.
  [[nodiscard]] auto nav2_values(int block = 1) const -> std::vector<std::uint8_t>;

  [[nodiscard]] auto geometry() const -> const GridGeometry& { return geometry_; }
  [[nodiscard]] auto footprint() const -> const Footprint& { return footprint_; }
  // Turns the footprint by 180° (see Footprint::turned). The cells stay as they are: inflation goes by the radii of the
  // footprint.
  void turn_footprint() { footprint_ = footprint_.turned(); }
  [[nodiscard]] auto inflation_radius() const -> double;

private:
  // What the layers and the floors give for a cell, before inflation.
  struct LayeredCell
  {
    Estimate cost;
    bool called_lethal{ false };
  };

  // Samples the layers in the cells of `windows`, which the map holds, except those that `skips` accepts.
  void sample_layers(const std::vector<CellWindow>& windows, int workers, const std::function<bool(Cell)>& skips = {});
  void sample_layers(CellWindow window, const std::function<bool(Cell)>& skips);
  void inflate(CellWindow window);
  [[nodiscard]] auto unknown_ground() const -> Estimate { return { .value = params_.unknown_cost, .confidence = 0.0 }; }
  [[nodiscard]] auto nav2_value(Cell cell) const -> std::uint8_t;
  [[nodiscard]] auto cost_or_unknown(Point point) const -> Estimate;

  GridGeometry geometry_;
  CostmapParams params_;
  Footprint footprint_;
  std::map<std::string, CostLayer, std::less<>> layers_;
  std::map<std::string, CostFloor, std::less<>> floors_;
  AreaFilter area_filter_;
  TileGrid<LayeredCell> base_;
  TileGrid<Estimate> inflated_;
};

}// namespace costmap
