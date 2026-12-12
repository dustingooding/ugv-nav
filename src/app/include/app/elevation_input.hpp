#pragma once

#include <expected>
#include <string>

#include <nlohmann/json.hpp>

#include "control/terrain.hpp"

namespace app {

using control::HeightGrid;

// The largest grid that a client can post, per axis. A 4096x4096 grid of doubles is about 134 MB. This limit is large,
// and it still rejects accidental or hostile grids.
inline constexpr int max_height_grid_dimension = 4096;

// Parses a sampled height grid that the client posts:
//   { "origin_x": m, "origin_y": m, "spacing": m, "columns": n, "rows": n, "heights": [row-major...] }
// Returns a message for a person when the grid values are invalid: spacing that is not positive, degenerate or too
// large dimensions, a heights array that is not columns*rows long, or a sample that is not finite. Malformed json
// (missing or wrong-type fields) throws a json exception.
auto parse_height_grid(const nlohmann::json& body) -> std::expected<HeightGrid, std::string>;

}// namespace app
