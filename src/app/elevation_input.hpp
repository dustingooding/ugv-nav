#pragma once

#include <expected>
#include <string>

#include <nlohmann/json.hpp>

#include "control/terrain.hpp"

namespace control::app {

// The largest grid a client may post, per axis. A 4096x4096 grid of doubles is ~134 MB, a
// generous ceiling that still rejects accidental or hostile giants.
inline constexpr int max_height_grid_dimension = 4096;

// Parses a sampled height grid posted by the client:
//   { "origin_x": m, "origin_y": m, "spacing": m, "columns": n, "rows": n, "heights": [row-major...] }
// Returns a human-readable message when the grid is semantically invalid (non-positive spacing,
// degenerate or oversized dimensions, a heights array that is not columns*rows long, or a non-finite
// sample). Structurally malformed json (missing or mistyped fields) still throws a json exception.
auto parse_height_grid(const nlohmann::json& body) -> std::expected<HeightGrid, std::string>;

}// namespace control::app
