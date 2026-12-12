#include "app/elevation_input.hpp"

#include <cmath>

namespace app {

using control::HeightGrid;

auto parse_height_grid(const nlohmann::json& body) -> std::expected<HeightGrid, std::string>
{
  HeightGrid grid{ .origin_x = body.at("origin_x").get<double>(),
    .origin_y = body.at("origin_y").get<double>(),
    .spacing = body.at("spacing").get<double>(),
    .columns = body.at("columns").get<int>(),
    .rows = body.at("rows").get<int>(),
    .heights = {} };

  if (not std::isfinite(grid.origin_x) or not std::isfinite(grid.origin_y)) {
    return std::unexpected("origin must be finite");
  }
  if (not std::isfinite(grid.spacing) or grid.spacing <= 0.0) { return std::unexpected("spacing must be positive"); }
  if (grid.columns < 2 or grid.rows < 2) { return std::unexpected("grid must be at least 2x2"); }
  if (grid.columns > max_height_grid_dimension or grid.rows > max_height_grid_dimension) {
    return std::unexpected("grid dimensions exceed the maximum");
  }

  const auto& heights = body.at("heights");
  const auto expected = static_cast<std::size_t>(grid.columns) * static_cast<std::size_t>(grid.rows);
  if (heights.size() != expected) {
    return std::unexpected("heights length must equal columns*rows");
  }

  grid.heights.reserve(expected);
  for (const auto& sample : heights) {
    const double height = sample.get<double>();
    if (not std::isfinite(height)) { return std::unexpected("heights must be finite"); }
    grid.heights.push_back(height);
  }
  return grid;
}

}// namespace app
