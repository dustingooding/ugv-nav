#pragma once

#include <Eigen/Geometry>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

// Strict conversion between configuration documents (JSON) and parameter structures.
//
// A structure takes part when a `describe(visitor, value)` overload in namespace config lists its fields:
//
//   template<typename Visitor> void describe(Visitor& visitor, control::Hill& hill)
//   {
//     visitor.field("x", hill.x);
//     ...
//   }
//
// Reading a document onto a value changes only the fields that the document states. A key that names no field, or a
// value of the wrong type, is refused with a ConfigError that gives its full path ("mpc.weights.turn_rat").
namespace config {

using Json = nlohmann::json;

class ConfigError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// The path of a member of the object at `parent`.
auto member_path(std::string_view parent, std::string_view key) -> std::string;
// The path of an element of the list at `parent`.
auto element_path(std::string_view parent, std::size_t index) -> std::string;
// The text of a path for an error message: "(document)" for the root.
auto display_path(std::string_view path) -> std::string;
// The name of the JSON type of `value` ("string", "number", ...).
auto type_name(const Json& value) -> std::string;

// The names of the values of an enum, in a specialization for each enum that takes part.
template<typename Enum> struct EnumNames;

template<typename T> struct Codec;

class Reader
{
public:
  Reader(const Json& object, std::string path);

  template<typename T> void field(std::string_view key, T& value)
  {
    known_keys_.emplace_back(key);
    const auto found = object_.find(key);
    if (found != object_.end()) { Codec<T>::read(*found, value, member_path(path_, key)); }
  }

  // Refuses the keys of the object that no field named.
  void refuse_unknown_keys() const;

private:
  const Json& object_;
  std::string path_;
  std::vector<std::string> known_keys_;
};

class Writer
{
public:
  template<typename T> void field(std::string_view key, const T& value) { object_[std::string{ key }] = Codec<T>::write(value); }

  [[nodiscard]] auto document() && -> Json { return std::move(object_); }

private:
  Json object_ = Json::object();
};

template<typename T>
concept Described = requires(Writer& writer, T& value) { describe(writer, value); };

template<Described T> struct Codec<T>
{
  static void read(const Json& document, T& value, const std::string& path)
  {
    if (not document.is_object()) {
      throw ConfigError(display_path(path) + ": expected an object, found " + type_name(document));
    }
    Reader reader{ document, path };
    describe(reader, value);
    reader.refuse_unknown_keys();
  }
  static auto write(const T& value) -> Json
  {
    // describe() takes a mutable value, so the writer lists the fields of a copy.
    T copy = value;
    Writer writer;
    describe(writer, copy);
    return std::move(writer).document();
  }
};

// A finite number, or "inf" / "-inf" (JSON has no infinity).
template<> struct Codec<double>
{
  static void read(const Json& document, double& value, const std::string& path);
  static auto write(double value) -> Json;
};

template<> struct Codec<int>
{
  static void read(const Json& document, int& value, const std::string& path);
  static auto write(int value) -> Json { return value; }
};

template<> struct Codec<std::uint32_t>
{
  static void read(const Json& document, std::uint32_t& value, const std::string& path);
  static auto write(std::uint32_t value) -> Json { return value; }
};

template<> struct Codec<bool>
{
  static void read(const Json& document, bool& value, const std::string& path);
  static auto write(bool value) -> Json { return value; }
};

template<> struct Codec<std::string>
{
  static void read(const Json& document, std::string& value, const std::string& path);
  static auto write(const std::string& value) -> Json { return value; }
};

// A document kept as it is, for a consumer that reads it later: an object, which replaces the present value.
template<> struct Codec<Json>
{
  static void read(const Json& document, Json& value, const std::string& path);
  static auto write(const Json& value) -> Json { return value; }
};

// A pose in its parent frame, as in a URDF <origin>: { "xyz": [x, y, z], "rpy": [roll, pitch, yaw] } [m, rad]. Both
// members are optional; a missing one keeps its value. The rotation is about the fixed axes x, then y, then z.
template<> struct Codec<Eigen::Isometry3d>
{
  static void read(const Json& document, Eigen::Isometry3d& value, const std::string& path);
  static auto write(const Eigen::Isometry3d& value) -> Json;
};

// A point in the x-y plane of its frame: [x, y] [m].
template<> struct Codec<Eigen::Vector2d>
{
  static void read(const Json& document, Eigen::Vector2d& value, const std::string& path);
  static auto write(const Eigen::Vector2d& value) -> Json;
};

// An inertia tensor: { "diagonal": [ixx, iyy, izz] } or { "matrix": [[...], [...], [...]] } [kg·m²].
template<> struct Codec<Eigen::Matrix3d>
{
  static void read(const Json& document, Eigen::Matrix3d& value, const std::string& path);
  static auto write(const Eigen::Matrix3d& value) -> Json;
};

template<typename Enum>
  requires std::is_enum_v<Enum>
struct Codec<Enum>
{
  static void read(const Json& document, Enum& value, const std::string& path)
  {
    if (document.is_string()) {
      for (const auto& [candidate, name] : EnumNames<Enum>::names) {
        if (document.get<std::string>() == name) {
          value = candidate;
          return;
        }
      }
    }
    std::string choices;
    for (const auto& [candidate, name] : EnumNames<Enum>::names) {
      choices += (choices.empty() ? "" : ", ") + std::string{ name };
    }
    throw ConfigError(display_path(path) + ": expected one of " + choices + ", found " + document.dump());
  }
  static auto write(Enum value) -> Json
  {
    for (const auto& [candidate, name] : EnumNames<Enum>::names) {
      if (candidate == value) { return std::string{ name }; }
    }
    return nullptr;
  }
};

// null empties the optional. An object or value fills it: onto its present value, or onto a default value.
template<typename T> struct Codec<std::optional<T>>
{
  static void read(const Json& document, std::optional<T>& value, const std::string& path)
  {
    if (document.is_null()) {
      value.reset();
      return;
    }
    if (not value) { value.emplace(); }
    Codec<T>::read(document, *value, path);
  }
  static auto write(const std::optional<T>& value) -> Json { return value ? Codec<T>::write(*value) : Json(nullptr); }
};

// A list is replaced as a whole. Each element is read onto a default value.
template<typename T> struct Codec<std::vector<T>>
{
  static void read(const Json& document, std::vector<T>& value, const std::string& path)
  {
    if (not document.is_array()) {
      throw ConfigError(display_path(path) + ": expected a list, found " + type_name(document));
    }
    std::vector<T> elements(document.size());
    for (std::size_t index = 0; index < document.size(); ++index) {
      Codec<T>::read(document[index], elements[index], element_path(path, index));
    }
    value = std::move(elements);
  }
  static auto write(const std::vector<T>& value) -> Json
  {
    Json list = Json::array();
    for (const auto& element : value) { list.push_back(Codec<T>::write(element)); }
    return list;
  }
};

// Reads `document` onto `value`. Fields that the document does not state keep their value. `path` names the document
// in error messages.
template<typename T> void read_onto(const Json& document, T& value, const std::string& path = {})
{
  Codec<T>::read(document, value, path);
}

template<typename T> auto to_json(const T& value) -> Json { return Codec<T>::write(value); }

}// namespace config
