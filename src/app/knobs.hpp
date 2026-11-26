#pragma once

#include <functional>
#include <string>
#include <string_view>
#include <vector>

#include "app/app_settings.hpp"

namespace control::app {

// One tunable parameter. Values are stored in SI units; display_scale converts for presentation (e.g. rad -> deg).
struct Knob
{
  std::string key;
  std::string group;
  std::string label;
  std::string unit;
  double min{};
  double max{};
  double display_scale{ 1.0 };
  bool logarithmic{ false };
  bool integer{ false };
  std::function<double(const AppSettings&)> get;
  std::function<void(AppSettings&, double)> set;
};

// The knobs that apply to each vehicle type. Shared knobs act on the active vehicle's setup.
class KnobRegistry
{
public:
  KnobRegistry();

  [[nodiscard]] auto knobs(VehicleKind vehicle) const -> const std::vector<Knob>&;
  [[nodiscard]] auto find(VehicleKind vehicle, std::string_view key) const -> const Knob*;

  // Applies to the settings' active vehicle. Clamps to range (rounds integer knobs); false for unknown keys.
  auto apply(AppSettings& settings, std::string_view key, double value) const -> bool;

private:
  std::vector<Knob> ackermann_knobs_;
  std::vector<Knob> skid_steer_knobs_;
};

}// namespace control::app
