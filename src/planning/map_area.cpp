#include "planning/map_area.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace planning {

namespace {
  using costmap::GridGeometry;
  using costmap::Point;

  struct Box
  {
    Point lower_left;
    Point upper_right;
  };

  auto box_of(const GridGeometry& grid) -> Box
  {
    return { .lower_left = { .x = grid.origin_x, .y = grid.origin_y },
      .upper_right = { .x = grid.origin_x + grid.columns * grid.resolution,
        .y = grid.origin_y + grid.rows * grid.resolution } };
  }

  auto around(const Box& first, const Box& second) -> Box
  {
    return { .lower_left = { .x = std::min(first.lower_left.x, second.lower_left.x),
               .y = std::min(first.lower_left.y, second.lower_left.y) },
      .upper_right = { .x = std::max(first.upper_right.x, second.upper_right.x),
        .y = std::max(first.upper_right.y, second.upper_right.y) } };
  }

  auto box_around(const Leg& leg, double margin) -> Box
  {
    const auto [min_x, max_x] = std::minmax({ leg.from.x, leg.to.x });
    const auto [min_y, max_y] = std::minmax({ leg.from.y, leg.to.y });
    return { .lower_left = { .x = min_x - margin, .y = min_y - margin },
      .upper_right = { .x = max_x + margin, .y = max_y + margin } };
  }

  auto box_around(const std::vector<Leg>& legs, double margin) -> Box
  {
    auto box = box_around(legs.front(), margin);
    for (const auto& leg : legs) { box = around(box, box_around(leg, margin)); }
    return box;
  }

  // The grid over `box`, on the lattice of `home`. It ends on whole tiles from the origin of `home`, so that it does
  // not change with each small change of the box.
  auto grid_over(const Box& box, const GridGeometry& home) -> GridGeometry
  {
    const double tile = costmap::TileGrid<char>::tile_side * home.resolution;
    const auto below = [&](double value, double origin) { return origin + std::floor((value - origin) / tile) * tile; };
    const auto above = [&](double value, double origin) { return origin + std::ceil((value - origin) / tile) * tile; };
    return GridGeometry::covering(
      { .x = below(box.lower_left.x, home.origin_x), .y = below(box.lower_left.y, home.origin_y) },
      { .x = above(box.upper_right.x, home.origin_x), .y = above(box.upper_right.y, home.origin_y) },
      home.resolution);
  }

  auto area_of(const GridGeometry& grid) -> double
  {
    return static_cast<double>(grid.cell_count()) * grid.resolution * grid.resolution;
  }

  // Whether the leg crosses the box.
  auto crosses(const Leg& leg, const Box& box) -> bool
  {
    double enters = 0.0;
    double leaves = 1.0;
    const auto clip = [&](double from, double to, double low, double high) {
      const double step = to - from;
      if (step == 0.0) { return from >= low and from <= high; }
      const auto [first, last] = std::minmax({ (low - from) / step, (high - from) / step });
      enters = std::max(enters, first);
      leaves = std::min(leaves, last);
      return enters <= leaves;
    };
    return clip(leg.from.x, leg.to.x, box.lower_left.x, box.upper_right.x)
           and clip(leg.from.y, leg.to.y, box.lower_left.y, box.upper_right.y);
  }

  auto wide_enough(const std::vector<Leg>& legs, double clearance, const std::function<bool(Point)>& covers) -> bool
  {
    const auto clear_at = [&](Point point) {
      const std::array<Point, 4> corners{ { { point.x - clearance, point.y - clearance },
        { point.x + clearance, point.y - clearance },
        { point.x - clearance, point.y + clearance },
        { point.x + clearance, point.y + clearance } } };
      return std::ranges::all_of(corners, covers);
    };
    return std::ranges::all_of(legs, [&](const Leg& leg) {
      const double length = std::hypot(leg.to.x - leg.from.x, leg.to.y - leg.from.y);
      const int steps = std::max(1, static_cast<int>(std::ceil(length / clearance)));
      for (int step = 0; step <= steps; ++step) {
        const double along = static_cast<double>(step) / steps;
        const Point point{ .x = std::lerp(leg.from.x, leg.to.x, along), .y = std::lerp(leg.from.y, leg.to.y, along) };
        if (not clear_at(point)) { return false; }
      }
      return true;
    });
  }
}// namespace

auto legs_of(const control::Path& path, costmap::Point vehicle) -> std::vector<Leg>
{
  constexpr double piece = 10.0;// [m]
  std::vector<Leg> legs{ { .from = vehicle, .to = vehicle } };
  const auto place_at = [&](double distance) {
    const auto at = path.sample(distance);
    return Point{ .x = at.x, .y = at.y };
  };
  const auto join = [&](double from, double to) { legs.push_back({ .from = place_at(from), .to = place_at(to) }); };
  const int pieces = std::max(1, static_cast<int>(std::ceil(path.length() / piece)));
  for (int i = 0; i < pieces; ++i) { join(path.length() * i / pieces, path.length() * (i + 1) / pieces); }
  const auto knots = path.knots();
  for (std::size_t i = 1; i < knots.size(); ++i) { join(knots[i - 1].distance, knots[i].distance); }
  if (path.is_closed() and not knots.empty()) { join(knots.back().distance, knots.front().distance); }
  return legs;
}

auto wider_area(const MapArea& now,
  const std::function<bool(costmap::Point)>& covers,
  const GridGeometry& home,
  const std::vector<Leg>& legs,
  const MapAreaParams& params) -> std::optional<MapArea>
{
  if (legs.empty() or wide_enough(legs, params.clearance, covers)) { return std::nullopt; }
  const auto needed = box_around(legs, params.margin);
  const auto known = now.holds ? box_of(home) : around(box_of(home), box_of(now.geometry));
  const auto joined = grid_over(around(known, needed), home);
  if (area_of(joined) <= params.largest_box) { return MapArea{ .geometry = joined, .holds = {} }; }
  const auto alone = grid_over(needed, home);
  if (area_of(alone) <= params.largest_box) { return MapArea{ .geometry = alone, .holds = {} }; }
  return MapArea{ .geometry = alone, .holds = [legs, margin = params.margin](Point lower_left, Point upper_right) {
    const Box reach{ .lower_left = { .x = lower_left.x - margin, .y = lower_left.y - margin },
      .upper_right = { .x = upper_right.x + margin, .y = upper_right.y + margin } };
    return std::ranges::any_of(legs, [&](const Leg& leg) { return crosses(leg, reach); });
  } };
}

}// namespace planning
