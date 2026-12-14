#pragma once

#include <filesystem>
#include <string_view>

#include "config/fields.hpp"

namespace config {

// Parses a JSON document that may hold // and /* */ comments. `source` names the document in error messages.
auto parse_document(std::string_view text, std::string_view source) -> Json;
// Reads and parses the file at `path`.
auto load_document(const std::filesystem::path& path) -> Json;

// Merges `patch` into `base`: an object merges member by member; any other value, null and lists included, replaces
// the value at its place.
void merge(Json& base, const Json& patch);

// The patch of one assignment "dotted.path=value". The value is parsed as JSON; text that is not JSON is a string.
auto assignment_patch(std::string_view assignment) -> Json;

}// namespace config
