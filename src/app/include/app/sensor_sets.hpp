#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "control/sensor_spec.hpp"

namespace app {

// The sensors of a vehicle, from one file. The mounts are in the chassis of the vehicle.
struct SensorSetPreset
{
  std::string name;
  std::string description;
  control::SensorSet sensors;
};

// The preset of that name, or null.
auto find_sensor_set(const std::vector<SensorSetPreset>& presets, std::string_view name) -> const SensorSetPreset*;

}// namespace app
