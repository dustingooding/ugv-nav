#include "config/document.hpp"

#include <fstream>
#include <sstream>
#include <string>

namespace config {

auto parse_document(std::string_view text, std::string_view source) -> Json
{
  try {
    return Json::parse(text, nullptr, true, true);
  } catch (const Json::parse_error& error) {
    throw ConfigError(std::string{ source } + ": " + error.what());
  }
}

auto load_document(const std::filesystem::path& path) -> Json
{
  std::ifstream file{ path };
  if (not file) { throw ConfigError(path.string() + ": cannot open"); }
  std::stringstream text;
  text << file.rdbuf();
  return parse_document(text.str(), path.string());
}

void merge(Json& base, const Json& patch)
{
  if (not patch.is_object() or not base.is_object()) {
    base = patch;
    return;
  }
  for (const auto& [key, value] : patch.items()) {
    if (base.contains(key)) {
      merge(base[key], value);
    } else {
      base[key] = value;
    }
  }
}

auto assignment_patch(std::string_view assignment) -> Json
{
  const auto equals = assignment.find('=');
  if (equals == std::string_view::npos) {
    throw ConfigError("assignment " + std::string{ assignment } + ": expected path=value");
  }
  const auto path = assignment.substr(0, equals);
  const auto text = assignment.substr(equals + 1);

  Json value = Json::parse(text, nullptr, false, true);
  if (value.is_discarded()) { value = std::string{ text }; }

  std::vector<std::string> keys;
  std::size_t start = 0;
  while (true) {
    const auto dot = path.find('.', start);
    const auto key = path.substr(start, dot == std::string_view::npos ? std::string_view::npos : dot - start);
    if (key.empty()) { throw ConfigError("assignment " + std::string{ assignment } + ": empty key in the path"); }
    keys.emplace_back(key);
    if (dot == std::string_view::npos) { break; }
    start = dot + 1;
  }

  Json patch = std::move(value);
  for (auto key = keys.rbegin(); key != keys.rend(); ++key) { patch = Json{ { *key, std::move(patch) } }; }
  return patch;
}

}// namespace config
