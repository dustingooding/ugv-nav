#include "app/sensor_switches.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace app {

using control::EstimateStatus;
using control::PositionSource;
using nlohmann::json;
using sim::VehicleSensor;

namespace {
  auto source_name(PositionSource source) -> const char*
  {
    switch (source) {
    case PositionSource::none:
      return "none";
    case PositionSource::code_only:
      return "code_only";
    case PositionSource::rtk_float:
      return "rtk_float";
    case PositionSource::rtk_fixed:
      return "rtk_fixed";
    case PositionSource::external_filter:
      return "external_filter";
    case PositionSource::ground_truth:
      return "ground_truth";
    }
    return "";
  }
}// namespace

auto to_string(EstimateStatus status) -> const char*
{
  switch (status) {
  case EstimateStatus::initializing:
    return "initializing";
  case EstimateStatus::aligned:
    return "aligned";
  case EstimateStatus::dead_reckoning:
    return "dead_reckoning";
  case EstimateStatus::invalid:
    return "invalid";
  }
  return "";
}

auto to_string(VehicleSensor sensor) -> const char*
{
  switch (sensor) {
  case VehicleSensor::gnss:
    return "gnss";
  case VehicleSensor::imu:
    return "imu";
  case VehicleSensor::compass:
    return "compass";
  case VehicleSensor::wheel_speed:
    return "wheel_speed";
  case VehicleSensor::steering:
    return "steering";
  case VehicleSensor::drive:
    return "drive";
  case VehicleSensor::navigation_filter:
    return "navigation_filter";
  }
  return "";
}

auto parse_vehicle_sensor(std::string_view text) -> std::optional<VehicleSensor>
{
  const auto* const found =
    std::ranges::find_if(sim::vehicle_sensors, [&](VehicleSensor sensor) { return text == to_string(sensor); });
  if (found == sim::vehicle_sensors.end()) { return std::nullopt; }
  return *found;
}

void switch_sensor(AnySimulation& simulation, AppSettings& settings, std::string_view name, bool on)
{
  const auto sensor = parse_vehicle_sensor(name);
  if (not sensor) { throw std::invalid_argument("unknown sensor: " + std::string{ name }); }
  std::visit(
    [&](auto& active) {
      if (not active.has_sensor(*sensor)) {
        throw std::invalid_argument("the vehicle has no such sensor now: " + std::string{ name });
      }
      auto& silent = settings.simulation.silent_sensors;
      if (on) {
        silent.erase(*sensor);
      } else {
        silent.insert(*sensor);
      }
      active.set_silent_sensors(silent);
    },
    simulation);
}

auto sensors_to_json(const AnySimulation& simulation) -> json
{
  return std::visit(
    [](const auto& active) {
      json sensors = json::object();
      for (const auto sensor : sim::vehicle_sensors) {
        sensors[to_string(sensor)] = { { "available", active.has_sensor(sensor) },
          { "on", not active.config().silent_sensors.contains(sensor) } };
      }
      return sensors;
    },
    simulation);
}

auto estimate_to_json(const AnySimulation& simulation) -> json
{
  return std::visit(
    [](const auto& active) -> json {
      const auto& estimate = active.last_estimate();
      if (not estimate) { return nullptr; }
      const auto& covariance = estimate->pose_covariance;
      return { { "position_source", source_name(estimate->position_source) },
        { "from_backup", estimate->from_backup },
        { "x", estimate->state.x },
        { "y", estimate->state.y },
        { "position_covariance", { covariance(0, 0), covariance(0, 1), covariance(1, 1) } },
        { "rejected_fixes", estimate->rejected_fixes },
        { "position_resets", estimate->position_resets },
        { "position_deviation", std::sqrt(covariance(0, 0) + covariance(1, 1)) },
        { "heading_deviation", std::sqrt(covariance(2, 2)) },
        { "speed_deviation", std::sqrt(estimate->speed_variance) },
        { "position_status", to_string(estimate->status.position) },
        { "heading_status", to_string(estimate->status.heading) },
        { "speed_status", to_string(estimate->status.speed) },
        { "age", active.time() - estimate->valid_at },
        { "wheels_aid", estimate->wheels_aid } };
    },
    simulation);
}

}// namespace app
