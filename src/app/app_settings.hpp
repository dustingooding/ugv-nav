#pragma once

#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>

#include "control/closed_loop_simulation.hpp"
#include "control/default_tuning.hpp"
#include "control/geodesy.hpp"
#include "control/local_grade.hpp"
#include "control/surface.hpp"
#include "control/terrain_aware_model.hpp"

namespace control::app {

enum class VehicleKind { ackermann, skid_steer };

auto to_string(VehicleKind kind) -> const char*;
auto parse_vehicle_kind(std::string_view text) -> std::optional<VehicleKind>;

// Everything that is specific to one vehicle type: the controller's kinematic
// model (its belief about the geometry), the true plant, MPC tuning and the
// speed profile it can sensibly follow. The controller assumes the plant's body
// (mass, rolling resistance, drag) is known.
template<typename Model, typename PlantParams> struct VehicleSetup
{
  Model controller_model;
  PlantParams plant;
  MpcConfig mpc;
  SpeedProfileParams speed_profile;
};

using AckermannSetup = VehicleSetup<AckermannModel, AckermannPlantParams>;
using SkidSteerSetup = VehicleSetup<SkidSteerModel, SkidSteerPlantParams>;

template<typename Defaults, typename Setup> auto default_setup() -> Setup
{
  return Setup{ .controller_model = Defaults::model(),
    .plant = Defaults::plant(),
    .mpc = Defaults::mpc(),
    .speed_profile = Defaults::speed_profile() };
}

struct AppSettings
{
  VehicleKind vehicle{ VehicleKind::ackermann };
  AckermannSetup ackermann{ default_setup<AckermannDefaults, AckermannSetup>() };
  SkidSteerSetup skid_steer{ default_setup<SkidSteerDefaults, SkidSteerSetup>() };
  SimulationConfig simulation{};// shared timing, tolerance and noise;
                                // speed_profile comes from the active setup
  double time_scale{ 1.0 };
  // Geodetic origin of the local east/north frame (default: the Royal
  // Observatory, Greenwich).
  GeodeticPosition datum{ .latitude_deg = 51.4778, .longitude_deg = -0.0015 };
  std::string terrain{ "flat" };// name of a terrain preset
  double terrain_scale{ 1.0 };
  // When false, the controller predicts on flat ground while the plant drives
  // the real terrain.
  bool terrain_aware_prediction{ true };
  std::string surface{ "dry" };// name of a surface (friction) preset
  double surface_grip_scale{ 1.0 };// scales the whole field's grip (1 = as designed, lower = slicker)
  // Optional sampled elevation (a DEM) added on top of the named terrain preset; null when unset.
  std::shared_ptr<const HeightGrid> elevation_samples;
};

// The active terrain: the named preset, scaled.
auto active_terrain(const AppSettings& settings) -> Terrain;
// The active surface friction field: the named preset with its grip scaled.
auto active_surface(const AppSettings& settings) -> SurfaceField;

// Calls `function` with the active vehicle's setup. Both setups share member
// names, so generic code works.
template<typename Settings, typename Function> decltype(auto) with_active_setup(Settings& settings, Function&& function)
{
  if (settings.vehicle == VehicleKind::ackermann) { return function(settings.ackermann); }
  return function(settings.skid_steer);
}

using AckermannController = MpcController<TerrainAwareModel<AckermannModel>>;
using SkidSteerController = MpcController<TerrainAwareModel<SkidSteerModel>>;
using AckermannSimulation = ClosedLoopSimulation<AckermannPlant, AckermannController>;
using SkidSteerSimulation = ClosedLoopSimulation<SkidSteerPlant, SkidSteerController>;
using AnySimulation = std::variant<AckermannSimulation, SkidSteerSimulation>;

template<typename Simulation> auto setup_for(const AppSettings& settings) -> const auto&
{
  if constexpr (std::is_same_v<Simulation, AckermannSimulation>) {
    return settings.ackermann;
  } else {
    return settings.skid_steer;
  }
}

template<typename Setup> auto simulation_config(const AppSettings& settings, const Setup& setup) -> SimulationConfig
{
  auto config = settings.simulation;
  config.speed_profile = setup.speed_profile;
  // The planner holds the map: with terrain-aware prediction, speeds are planned
  // for the grade and for the surface's grip and rolling resistance.
  if (settings.terrain_aware_prediction) {
    config.speed_profile.ground = GroundCapability{ .terrain = active_terrain(settings),
      .body = setup.plant.body,
      .limits = setup.plant.longitudinal,
      .surface = active_surface(settings),
      .drive_grip_margin = setup.mpc.grip_margin };
  }
  return config;
}

// The controller's prediction model: its kinematic belief and the plant's body,
// on a flat plane. The grade is filled in each control cycle by the local-grade
// hook (an IMU surrogate) — the controller never holds the terrain map.
template<typename Setup> auto prediction_model(const Setup& setup)
{
  return TerrainAwareModel{ .kinematics = setup.controller_model, .terrain = Terrain{}, .body = setup.plant.body };
}

// Installs the hook that feeds the controller only the current local gradient
// (honest, map-free grade anticipation).
template<typename Simulation> void install_control_hook(Simulation& simulation, const AppSettings& settings)
{
  using Controller = std::decay_t<decltype(simulation.controller())>;
  using Plant = std::decay_t<decltype(simulation.plant())>;
  simulation.set_control_hook(local_grade_hook<Controller, Plant>(settings.terrain_aware_prediction));
}

// Pushes the current settings into a running simulation of either type.
template<typename Simulation> void apply_settings(Simulation& simulation, const AppSettings& settings)
{
  const auto& setup = setup_for<Simulation>(settings);
  simulation.set_config(simulation_config(settings, setup));
  simulation.plant().set_params(setup.plant);
  simulation.plant().set_terrain(active_terrain(settings));
  simulation.plant().set_surface(active_surface(settings));
  simulation.controller().set_model(prediction_model(setup));
  simulation.controller().set_config(setup.mpc);
  install_control_hook(simulation, settings);
}

// Builds a simulation of the settings' active vehicle type at rest at `pose`.
auto make_simulation(const AppSettings& settings, const VehicleState& pose) -> AnySimulation;

}// namespace control::app
