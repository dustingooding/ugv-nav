#pragma once

#include <optional>
#include <string_view>

#include <nlohmann/json.hpp>

#include "app/app_settings.hpp"

namespace app {

auto to_string(control::EstimateStatus status) -> const char*;
auto to_string(sim::VehicleSensor sensor) -> const char*;
auto parse_vehicle_sensor(std::string_view text) -> std::optional<sim::VehicleSensor>;

// Silences a sensor of the running simulation, or lets it speak again. The settings keep the choice for the next
// simulation. Throws std::invalid_argument for a name of no sensor, and for a sensor that the vehicle does not have.
void switch_sensor(AnySimulation& simulation, AppSettings& settings, std::string_view name, bool on);

// Each sensor with whether the vehicle has it ("available") and whether it speaks ("on").
auto sensors_to_json(const AnySimulation& simulation) -> nlohmann::json;

// What the control side knows of its state: where the position comes from, the standard deviations, the age of the
// estimate and whether the wheels aid the speed. Null before the first estimate.
auto estimate_to_json(const AnySimulation& simulation) -> nlohmann::json;

}// namespace app
