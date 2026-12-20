#include "config/fields.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace config {

namespace {
  auto read_vector3(const Json& document, const std::string& path) -> Eigen::Vector3d
  {
    if (not document.is_array() or document.size() != 3) {
      throw ConfigError(display_path(path) + ": expected a list of 3 numbers, found " + document.dump());
    }
    Eigen::Vector3d vector;
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
      Codec<double>::read(document[static_cast<std::size_t>(axis)], vector(axis), element_path(path, static_cast<std::size_t>(axis)));
    }
    return vector;
  }

  auto write_vector3(const Eigen::Vector3d& vector) -> Json { return Json::array({ vector.x(), vector.y(), vector.z() }); }

  // Refuses the members of `document` that are not in `allowed`.
  void refuse_other_keys(const Json& document, std::initializer_list<std::string_view> allowed, const std::string& path)
  {
    for (const auto& [key, member] : document.items()) {
      if (std::ranges::find(allowed, key) == allowed.end()) {
        throw ConfigError(display_path(member_path(path, key)) + ": unknown key");
      }
    }
  }

  void require_object(const Json& document, const std::string& path)
  {
    if (not document.is_object()) {
      throw ConfigError(display_path(path) + ": expected an object, found " + type_name(document));
    }
  }

  // Rotation about the fixed axes x (roll), then y (pitch), then z (yaw).
  auto rotation_from_rpy(const Eigen::Vector3d& rpy) -> Eigen::Matrix3d
  {
    return (Eigen::AngleAxisd{ rpy.z(), Eigen::Vector3d::UnitZ() } * Eigen::AngleAxisd{ rpy.y(), Eigen::Vector3d::UnitY() }
            * Eigen::AngleAxisd{ rpy.x(), Eigen::Vector3d::UnitX() })
      .toRotationMatrix();
  }

  auto rpy_from_rotation(const Eigen::Matrix3d& rotation) -> Eigen::Vector3d
  {
    const double pitch = std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0));
    const double roll = std::atan2(rotation(2, 1), rotation(2, 2));
    const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
    return { roll, pitch, yaw };
  }
}// namespace

auto member_path(std::string_view parent, std::string_view key) -> std::string
{
  return parent.empty() ? std::string{ key } : std::string{ parent } + "." + std::string{ key };
}

auto element_path(std::string_view parent, std::size_t index) -> std::string
{
  return std::string{ parent } + "[" + std::to_string(index) + "]";
}

auto display_path(std::string_view path) -> std::string { return path.empty() ? "(document)" : std::string{ path }; }

auto type_name(const Json& value) -> std::string { return value.type_name(); }

Reader::Reader(const Json& object, std::string path) : object_{ object }, path_{ std::move(path) } {}

void Reader::refuse_unknown_keys() const
{
  for (const auto& [key, value] : object_.items()) {
    if (std::ranges::find(known_keys_, key) == known_keys_.end()) {
      throw ConfigError(display_path(member_path(path_, key)) + ": unknown key");
    }
  }
}

void Codec<double>::read(const Json& document, double& value, const std::string& path)
{
  if (document.is_number()) {
    value = document.get<double>();
    return;
  }
  if (document.is_string()) {
    const auto text = document.get<std::string>();
    if (text == "inf") {
      value = std::numeric_limits<double>::infinity();
      return;
    }
    if (text == "-inf") {
      value = -std::numeric_limits<double>::infinity();
      return;
    }
  }
  throw ConfigError(display_path(path) + ": expected a number (or \"inf\"), found " + document.dump());
}

auto Codec<double>::write(double value) -> Json
{
  if (std::isinf(value)) { return value > 0.0 ? "inf" : "-inf"; }
  return value;
}

void Codec<int>::read(const Json& document, int& value, const std::string& path)
{
  if (not document.is_number_integer()) {
    throw ConfigError(display_path(path) + ": expected a whole number, found " + document.dump());
  }
  const auto whole = document.get<std::int64_t>();
  if (whole < std::numeric_limits<int>::min() or whole > std::numeric_limits<int>::max()) {
    throw ConfigError(display_path(path) + ": out of range, found " + document.dump());
  }
  value = static_cast<int>(whole);
}

void Codec<std::uint32_t>::read(const Json& document, std::uint32_t& value, const std::string& path)
{
  if (not document.is_number_integer() or document.get<std::int64_t>() < 0
      or document.get<std::int64_t>() > std::numeric_limits<std::uint32_t>::max()) {
    throw ConfigError(display_path(path) + ": expected a whole number from 0 to 4294967295, found " + document.dump());
  }
  value = static_cast<std::uint32_t>(document.get<std::int64_t>());
}

void Codec<bool>::read(const Json& document, bool& value, const std::string& path)
{
  if (not document.is_boolean()) {
    throw ConfigError(display_path(path) + ": expected true or false, found " + document.dump());
  }
  value = document.get<bool>();
}

void Codec<std::string>::read(const Json& document, std::string& value, const std::string& path)
{
  if (not document.is_string()) {
    throw ConfigError(display_path(path) + ": expected a string, found " + document.dump());
  }
  value = document.get<std::string>();
}

void Codec<Json>::read(const Json& document, Json& value, const std::string& path)
{
  require_object(document, path);
  value = document;
}

void Codec<Eigen::Isometry3d>::read(const Json& document, Eigen::Isometry3d& value, const std::string& path)
{
  require_object(document, path);
  refuse_other_keys(document, { "xyz", "rpy" }, path);
  if (document.contains("xyz")) { value.translation() = read_vector3(document.at("xyz"), member_path(path, "xyz")); }
  if (document.contains("rpy")) { value.linear() = rotation_from_rpy(read_vector3(document.at("rpy"), member_path(path, "rpy"))); }
}

auto Codec<Eigen::Isometry3d>::write(const Eigen::Isometry3d& value) -> Json
{
  Json pose{ { "xyz", write_vector3(value.translation()) } };
  if (not value.linear().isIdentity()) { pose["rpy"] = write_vector3(rpy_from_rotation(value.linear())); }
  return pose;
}

void Codec<Eigen::Vector2d>::read(const Json& document, Eigen::Vector2d& value, const std::string& path)
{
  if (not document.is_array() or document.size() != 2) {
    throw ConfigError(display_path(path) + ": expected a list of 2 numbers, found " + document.dump());
  }
  Codec<double>::read(document[0], value.x(), element_path(path, 0));
  Codec<double>::read(document[1], value.y(), element_path(path, 1));
}

auto Codec<Eigen::Vector2d>::write(const Eigen::Vector2d& value) -> Json { return Json::array({ value.x(), value.y() }); }

void Codec<Eigen::Matrix3d>::read(const Json& document, Eigen::Matrix3d& value, const std::string& path)
{
  require_object(document, path);
  refuse_other_keys(document, { "diagonal", "matrix" }, path);
  if (document.contains("diagonal") == document.contains("matrix")) {
    throw ConfigError(display_path(path) + ": expected exactly one of diagonal or matrix");
  }
  if (document.contains("diagonal")) {
    value = read_vector3(document.at("diagonal"), member_path(path, "diagonal")).asDiagonal();
    return;
  }
  const auto& rows = document.at("matrix");
  const auto rows_path = member_path(path, "matrix");
  if (not rows.is_array() or rows.size() != 3) {
    throw ConfigError(rows_path + ": expected 3 rows of 3 numbers, found " + rows.dump());
  }
  for (Eigen::Index row = 0; row < 3; ++row) {
    const auto index = static_cast<std::size_t>(row);
    value.row(row) = read_vector3(rows[index], element_path(rows_path, index)).transpose();
  }
}

auto Codec<Eigen::Matrix3d>::write(const Eigen::Matrix3d& value) -> Json
{
  if (value.isDiagonal(0.0)) { return Json{ { "diagonal", write_vector3(value.diagonal()) } }; }
  Json rows = Json::array();
  for (Eigen::Index row = 0; row < 3; ++row) { rows.push_back(write_vector3(value.row(row).transpose())); }
  return Json{ { "matrix", rows } };
}

}// namespace config
