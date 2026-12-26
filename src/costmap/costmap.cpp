#include "costmap/costmap.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <future>
#include <optional>
#include <ranges>
#include <utility>

namespace costmap {

namespace {
  // The confidence of the most confident lethal layer, when it makes the cell lethal: it has at least
  // `lethal_confidence`, and no layer that gives another cost has more confidence.
  auto deciding_lethal_confidence(const std::vector<Estimate>& estimates, double lethal_confidence)
    -> std::optional<double>
  {
    double for_lethal = 0.0;
    double against = 0.0;
    for (const auto& estimate : estimates) {
      auto& strongest = estimate.value >= lethal ? for_lethal : against;
      strongest = std::max(strongest, estimate.confidence);
    }
    const bool decides = for_lethal > 0.0 and for_lethal >= lethal_confidence and for_lethal >= against;
    return decides ? std::optional{ for_lethal } : std::nullopt;
  }

  // The cost of a cell from the estimates of its layers.
  auto cell_cost(const std::vector<Estimate>& estimates, const CostmapParams& params) -> Estimate
  {
    if (const auto confidence = deciding_lethal_confidence(estimates, params.lethal_confidence)) {
      return { .value = lethal, .confidence = *confidence };
    }
    const double unknown_cost = params.unknown_cost;
    const auto fused = fuse(estimates);
    if (fused.confidence <= 0.0) { return { .value = unknown_cost, .confidence = 0.0 }; }
    const double pulled = unknown_cost + fused.confidence * (fused.value - unknown_cost);
    return { .value = std::clamp(pulled, 0.0, static_cast<double>(max_graded)), .confidence = fused.confidence };
  }

  // The window grown by `cells` on each side, clipped to the grid.
  auto grown(CellWindow window, int cells, const GridGeometry& geometry) -> CellWindow
  {
    return { .first = { .column = std::max(0, window.first.column - cells), .row = std::max(0, window.first.row - cells) },
      .last = { .column = std::min(geometry.columns - 1, window.last.column + cells),
        .row = std::min(geometry.rows - 1, window.last.row + cells) } };
  }

  template<typename Visit> void for_each_cell(CellWindow window, Visit&& visit)
  {
    for (int row = window.first.row; row <= window.last.row; ++row) {
      for (int column = window.first.column; column <= window.last.column; ++column) {
        visit(Cell{ .column = column, .row = row });
      }
    }
  }

  // Visits points in each cell of `geometry` under `footprint` at `pose`: base_link, the outline, and the centers of
  // the cells inside it.
  template<typename Visit>
  void for_each_point_under(const Footprint& footprint, const Pose& pose, const GridGeometry& geometry, Visit&& visit)
  {
    const double cos_yaw = std::cos(pose.yaw);
    const double sin_yaw = std::sin(pose.yaw);
    const auto to_map = [&](Point local) {
      return Point{ .x = pose.x + cos_yaw * local.x - sin_yaw * local.y,
        .y = pose.y + sin_yaw * local.x + cos_yaw * local.y };
    };
    const auto to_local = [&](Point point) {
      const double dx = point.x - pose.x;
      const double dy = point.y - pose.y;
      return Point{ .x = cos_yaw * dx + sin_yaw * dy, .y = -sin_yaw * dx + cos_yaw * dy };
    };
    visit(Point{ .x = pose.x, .y = pose.y });
    const auto& outline = footprint.outline;
    if (outline.empty()) { return; }
    // Along the outline, at half the cell size.
    Point lower_left = to_map(outline.front());
    Point upper_right = lower_left;
    for (std::size_t i = 0; i < outline.size(); ++i) {
      const auto from = to_map(outline[i]);
      const auto to = to_map(outline[(i + 1) % outline.size()]);
      const double length = std::hypot(to.x - from.x, to.y - from.y);
      const int steps = std::max(1, static_cast<int>(std::ceil(2.0 * length / geometry.resolution)));
      for (int step = 0; step <= steps; ++step) {
        const double along = static_cast<double>(step) / steps;
        visit(Point{ .x = from.x + along * (to.x - from.x), .y = from.y + along * (to.y - from.y) });
      }
      lower_left = { .x = std::min(lower_left.x, from.x), .y = std::min(lower_left.y, from.y) };
      upper_right = { .x = std::max(upper_right.x, from.x), .y = std::max(upper_right.y, from.y) };
    }
    const auto window = geometry.cells_touching(lower_left, upper_right);
    if (window.empty()) { return; }
    for_each_cell(window, [&](Cell cell) {
      const auto center = geometry.center(cell);
      if (footprint.contains(to_local(center))) { visit(center); }
    });
  }
}// namespace

Costmap::Costmap(GridGeometry geometry, CostmapParams params, Footprint footprint)
  : geometry_{ geometry }, params_{ params }, footprint_{ std::move(footprint) },
    base_{ geometry, LayeredCell{ .cost = unknown_ground() } }, inflated_{ geometry, unknown_ground() }
{}

void Costmap::set_layer(const std::string& name, CostLayer layer) { layers_[name] = std::move(layer); }

void Costmap::remove_layer(const std::string& name) { layers_.erase(name); }

void Costmap::set_floor(const std::string& name, CostFloor floor) { floors_[name] = std::move(floor); }

void Costmap::remove_floor(const std::string& name) { floors_.erase(name); }

void Costmap::rebuild(int workers)
{
  sample_layers(base_.tiles(), workers);
  inflate(geometry_.all_cells());
}

void Costmap::rebuild(Point lower_left, Point upper_right)
{
  const auto window = geometry_.cells_touching(lower_left, upper_right);
  if (window.empty()) { return; }
  sample_layers(base_.parts_of(window), 1);
  inflate(grown(window, static_cast<int>(std::ceil(inflation_radius() / geometry_.resolution)), geometry_));
}

void Costmap::rebuild(std::span<const Point> points)
{
  if (points.empty()) { return; }
  for (const auto& point : points) {
    const auto cell = geometry_.cell_at(point.x, point.y);
    if (cell and base_.holds(*cell)) { sample_layers({ .first = *cell, .last = *cell }, {}); }
  }
  inflate(geometry_.all_cells());
}

auto Costmap::recenter(Point center) -> bool
{
  const auto moved = geometry_.recentered(center);
  if (moved == geometry_) { return false; }

  cover(moved);
  return true;
}

void Costmap::cover(const GridGeometry& geometry, const AreaFilter& holds, int workers)
{
  const auto cells_between = [&](double from, double to) {
    return static_cast<int>(std::lround((to - from) / geometry_.resolution));
  };
  const int shift_columns = cells_between(geometry_.origin_x, geometry.origin_x);
  const int shift_rows = cells_between(geometry_.origin_y, geometry.origin_y);
  TileGrid<LayeredCell> base{ geometry, LayeredCell{ .cost = unknown_ground() }, holds };
  const auto old_cell = [&](Cell cell) {
    return Cell{ .column = cell.column + shift_columns, .row = cell.row + shift_rows };
  };
  const auto known = [&, old = geometry_](Cell cell) {
    const auto place = old_cell(cell);
    return old.contains(place) and base_.holds(place);
  };
  for (const auto& tile : base.tiles()) {
    for_each_cell(tile, [&](Cell cell) {
      if (known(cell)) { base[cell] = base_[old_cell(cell)]; }
    });
  }
  const auto before = std::exchange(base_, std::move(base));
  const auto stays = [&, old = geometry_](Cell cell) {
    const auto place = old_cell(cell);
    return old.contains(place) and before.holds(place);
  };
  geometry_ = geometry;
  area_filter_ = holds;
  inflated_ = TileGrid<Estimate>{ geometry, unknown_ground(), holds };
  sample_layers(base_.tiles(), workers, stays);
  inflate(geometry_.all_cells());
}

auto Costmap::holds(Cell cell) const -> bool { return geometry_.contains(cell) and base_.holds(cell); }

auto Costmap::cells_held() const -> std::size_t
{
  std::size_t cells = 0;
  for (const auto& tile : base_.tiles()) { cells += tile.cell_count(); }
  return cells;
}

auto Costmap::at(double x, double y) const -> std::optional<Estimate>
{
  const auto cell = geometry_.cell_at(x, y);
  if (not cell) { return std::nullopt; }
  return inflated_.holds(*cell) ? inflated_[*cell] : Estimate{ .value = inscribed, .confidence = 0.0 };
}

auto Costmap::nav2_value(double x, double y) const -> std::uint8_t
{
  const auto cell = geometry_.cell_at(x, y);
  return cell ? nav2_value(*cell) : no_information;
}

auto Costmap::footprint_cost(const Pose& pose) const -> Estimate
{
  auto worst = cost_or_unknown({ .x = pose.x, .y = pose.y });
  for_each_point_under(footprint_, pose, geometry_, [&](Point point) {
    const auto cost = cost_or_unknown(point);
    if (cost.value > worst.value) { worst = cost; }
  });
  return worst;
}

auto Costmap::called_lethal(const Pose& pose) const -> bool
{
  bool called = false;
  for_each_point_under(footprint_, pose, geometry_, [&](Point point) {
    if (called) { return; }
    const auto cell = geometry_.cell_at(point.x, point.y);
    called = cell and base_.holds(*cell) and base_[*cell].called_lethal;
  });
  return called;
}

auto Costmap::path_cost(std::span<const Pose> poses) const -> PathCost
{
  PathCost result;
  if (poses.empty()) { return result; }
  double weighted_sum = 0.0;
  double previous_cost = 0.0;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    const double cost = footprint_cost(poses[i]).value;
    if (i > 0) {
      const double segment = std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
      result.length += segment;
      weighted_sum += 0.5 * (cost + previous_cost) * segment;
    }
    previous_cost = cost;
    result.highest = std::max(result.highest, cost);
    if (cost >= lethal and not result.first_lethal) { result.first_lethal = result.length; }
  }
  result.mean = result.length > 0.0 ? weighted_sum / result.length : result.highest;
  return result;
}

auto Costmap::cost_or_unknown(Point point) const -> Estimate
{
  return at(point.x, point.y).value_or(unknown_ground());
}

auto Costmap::nav2_values(int block) const -> std::vector<std::uint8_t>
{
  const auto block_of = [block](int cell) { return static_cast<std::size_t>(cell / block); };
  const auto blocks_over = [&](int cells) { return block_of(cells + block - 1); };
  const auto columns = blocks_over(geometry_.columns);
  std::vector<std::uint8_t> values(columns * blocks_over(geometry_.rows), no_information);
  for (const auto& tile : inflated_.tiles()) {
    for_each_cell(tile, [&](Cell cell) {
      const auto value = nav2_value(cell);
      auto& shown = values[block_of(cell.row) * columns + block_of(cell.column)];
      if (value != no_information and (shown == no_information or value > shown)) { shown = value; }
    });
  }
  return values;
}

auto Costmap::inflation_radius() const -> double
{
  return footprint_.circumscribed_radius() + params_.inflation_margin;
}

void Costmap::sample_layers(const std::vector<CellWindow>& windows, int workers, const std::function<bool(Cell)>& skips)
{
  std::atomic<std::size_t> next{ 0 };
  const auto work = [&] {
    for (auto index = next++; index < windows.size(); index = next++) { sample_layers(windows[index], skips); }
  };
  std::vector<std::future<void>> helpers;
  for (int helper = 1; helper < workers; ++helper) { helpers.push_back(std::async(std::launch::async, work)); }
  work();
  for (auto& helper : helpers) { helper.get(); }
}

void Costmap::sample_layers(CellWindow window, const std::function<bool(Cell)>& skips)
{
  std::vector<Estimate> estimates;
  for_each_cell(window, [&](Cell cell) {
    if (skips and skips(cell)) { return; }
    estimates.clear();
    const auto center = geometry_.center(cell);
    for (const auto& layer : layers_ | std::views::values) { estimates.push_back(layer(center)); }
    auto cost = cell_cost(estimates, params_);
    for (const auto& floor : floors_ | std::views::values) {
      if (const double least = floor(center); least > cost.value) { cost = { .value = least, .confidence = 1.0 }; }
    }
    base_[cell] = { .cost = cost,
      .called_lethal = cost.value >= lethal or deciding_lethal_confidence(estimates, 0.0).has_value() };
  });
}

void Costmap::inflate(CellWindow window)
{
  for (const auto& part : base_.parts_of(window)) {
    for_each_cell(part, [&](Cell cell) { inflated_[cell] = base_[cell].cost; });
  }
  const double radius = inflation_radius();
  const int reach = static_cast<int>(std::floor(radius / geometry_.resolution));
  if (reach <= 0) { return; }
  const double inscribed_radius = footprint_.inscribed_radius();
  const auto inflated_cost = [&](double distance) {
    if (distance <= inscribed_radius + 1e-9) { return static_cast<double>(inscribed); }
    return max_graded * std::exp(-params_.cost_scaling_factor * (distance - inscribed_radius));
  };
  // The lethal cells that can reach the window are within `reach` of it.
  const auto inflate_from = [&](Cell source) {
    if (base_[source].cost.value < lethal) { return; }
    for (int row = -reach; row <= reach; ++row) {
      for (int column = -reach; column <= reach; ++column) {
        const Cell target{ .column = source.column + column, .row = source.row + row };
        const bool in_window = target.column >= window.first.column and target.column <= window.last.column
                               and target.row >= window.first.row and target.row <= window.last.row;
        const double distance = geometry_.resolution * std::hypot(column, row);
        if (not in_window or distance > radius or not inflated_.holds(target)) { continue; }
        auto& cost = inflated_[target];
        const double value = inflated_cost(distance);
        if (value > cost.value) { cost = { .value = value, .confidence = 1.0 }; }
      }
    }
  };
  for (const auto& part : base_.parts_of(grown(window, reach, geometry_))) { for_each_cell(part, inflate_from); }
}

auto Costmap::nav2_value(Cell cell) const -> std::uint8_t
{
  if (not inflated_.holds(cell)) { return no_information; }
  const auto& cost = inflated_[cell];
  if (cost.confidence <= 0.0) { return no_information; }
  if (cost.value >= lethal) { return lethal; }
  if (cost.value >= inscribed) { return inscribed; }
  return static_cast<std::uint8_t>(std::clamp(std::round(cost.value), 0.0, static_cast<double>(max_graded)));
}

}// namespace costmap
