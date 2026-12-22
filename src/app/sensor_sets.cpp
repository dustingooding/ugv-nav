#include "app/sensor_sets.hpp"

#include <algorithm>

namespace app {

auto find_sensor_set(const std::vector<SensorSetPreset>& presets, std::string_view name) -> const SensorSetPreset*
{
  const auto found = std::ranges::find(presets, name, &SensorSetPreset::name);
  return found == presets.end() ? nullptr : &*found;
}

}// namespace app
