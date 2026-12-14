#pragma once

#include <string>

#include "app/configuration.hpp"

// The vehicles of the shipped configuration files (config/vehicles/), loaded once.
namespace shipped {

inline auto settings() -> const app::AppSettings&
{
  static const auto loaded = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  return loaded;
}

inline auto ackermann_setup(const std::string& name) -> const app::AckermannSetup&
{
  return std::get<app::AckermannSetup>(settings().vehicles.at(name).setup);
}

inline auto f150() -> const app::AckermannSetup& { return ackermann_setup("f150"); }
inline auto x_maxx() -> const app::AckermannSetup& { return ackermann_setup("x_maxx"); }
inline auto warthog() -> const app::SkidSteerSetup&
{
  return std::get<app::SkidSteerSetup>(settings().vehicles.at("warthog").setup);
}

}// namespace shipped
