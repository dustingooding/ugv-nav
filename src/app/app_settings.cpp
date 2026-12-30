#include "app/app_settings.hpp"

#include <algorithm>

#include "app/surfaces.hpp"
#include "app/terrains.hpp"

namespace app {

using control::SurfaceField;
using control::Terrain;
using control::VehicleState;

auto to_string(VehicleKind kind) -> const char* { return kind == VehicleKind::ackermann ? "ackermann" : "skid_steer"; }

auto is_ackermann(VehicleKind kind) -> bool { return kind == VehicleKind::ackermann; }

auto kind_of(const Vehicle& vehicle) -> VehicleKind
{
  return std::holds_alternative<AckermannSetup>(vehicle.setup) ? VehicleKind::ackermann : VehicleKind::skid_steer;
}

auto active_kind(const AppSettings& settings) -> VehicleKind { return kind_of(active_vehicle(settings)); }

auto active_terrain(const AppSettings& settings) -> Terrain
{
  const auto* preset = find_terrain(settings.terrains, settings.terrain);
  Terrain terrain = preset != nullptr ? scaled(preset->terrain, settings.terrain_scale) : Terrain{};
  terrain.samples = settings.elevation_samples;
  return terrain;
}

auto active_surface(const AppSettings& settings) -> SurfaceField
{
  const auto* preset = find_surface(settings.surfaces, settings.surface);
  return preset != nullptr ? grip_scaled(preset->surface, settings.surface_grip_scale) : SurfaceField{};
}

auto mapped_surface(const AppSettings& settings) -> SurfaceField
{
  if (not settings.map_surface) { return active_surface(settings); }
  const auto* preset = find_surface(settings.surfaces, *settings.map_surface);
  return preset != nullptr ? preset->surface : SurfaceField{};
}

auto mapped_surface_name(const AppSettings& settings) -> const std::string&
{
  return settings.map_surface ? *settings.map_surface : settings.surface;
}

auto active_zones(const AppSettings& settings) -> std::vector<costmap::Zone>
{
  if (not settings.zone_set) { return {}; }
  const auto found = std::ranges::find(settings.zone_sets, *settings.zone_set, &ZoneSet::name);
  return found == settings.zone_sets.end() ? std::vector<costmap::Zone>{} : found->zones;
}

auto active_sensor_set(const AppSettings& settings) -> control::SensorSet
{
  const auto* preset = find_sensor_set(settings.sensor_sets, settings.sensor_set);
  return preset == nullptr ? control::SensorSet{} : preset->sensors;
}

auto senses_ground(const AppSettings& settings) -> bool
{
  const auto* preset = find_sensor_set(settings.sensor_sets, settings.sensor_set);
  return settings.costmap.sensing.enabled.value_or(preset == nullptr or preset->senses_ground);
}

auto to_string(AckermannDrive drive) -> const char* { return drive == AckermannDrive::direct ? "direct" : "guided"; }

auto parse_ackermann_drive(std::string_view text) -> std::optional<AckermannDrive>
{
  if (text == "direct") { return AckermannDrive::direct; }
  if (text == "guided") { return AckermannDrive::guided; }
  return std::nullopt;
}

namespace {
  auto choice_name(const std::string& vehicle, AckermannDrive drive) -> std::string
  {
    return drive == AckermannDrive::guided ? vehicle + "_guided" : vehicle;
  }
}// namespace

auto vehicle_label(const AppSettings& settings) -> std::string
{
  const bool steers = is_ackermann(active_kind(settings));
  return choice_name(settings.vehicle, steers ? active_ackermann_setup(settings).drive.kind : AckermannDrive::direct);
}

auto vehicle_choices(const AppSettings& settings) -> std::vector<VehicleChoice>
{
  std::vector<VehicleChoice> choices;
  for (const auto& [name, vehicle] : settings.vehicles) {
    const auto label = vehicle.label.empty() ? name : vehicle.label;
    const auto* setup = std::get_if<AckermannSetup>(&vehicle.setup);
    if (not setup or not setup->drive.has_autopilot) {
      choices.push_back({ .name = name, .label = label, .vehicle = name });
      continue;
    }
    for (const auto& [drive, suffix] :
      { std::pair{ AckermannDrive::direct, " – Direct" }, std::pair{ AckermannDrive::guided, " – Guided" } }) {
      choices.push_back({ .name = choice_name(name, drive), .label = label + suffix, .vehicle = name, .drive = drive });
    }
  }
  return choices;
}

auto choose_vehicle(AppSettings& settings, std::string_view name) -> bool
{
  const auto choices = vehicle_choices(settings);
  const auto choice = std::ranges::find(choices, name, &VehicleChoice::name);
  if (choice == choices.end()) { return false; }
  settings.vehicle = choice->vehicle;
  if (is_ackermann(active_kind(settings))) { active_ackermann_setup(settings).drive.kind = choice->drive; }
  return true;
}

namespace {
  // The autopilot starts before the companion, and its oscillator is off by a few parts per million.
  constexpr control::ClockModel autopilot_clock{ .offset = 18.0, .rate_error_ppm = 50.0 };
}// namespace

auto make_simulation(const AppSettings& settings, const VehicleState& pose) -> AnySimulation
{
  if (is_ackermann(active_kind(settings))) {
    const auto& setup = active_ackermann_setup(settings);
    AckermannPlant plant{ simulated_plant(setup), pose, active_terrain(settings), active_surface(settings) };
    AckermannVehicle::Controller controller{ prediction_model(setup), setup.mpc };
    if (setup.drive.kind == AckermannDrive::guided) {
      GuidedAckermannSimulation simulation{ simulation_config(settings, setup),
        AutopilotPlant{ std::move(plant), autopilot_params(setup) },
        std::move(controller),
        GuidedAckermannVehicle::GroundEstimator{
          prediction_model(setup), ground_estimator_config<GuidedAckermannVehicle>(setup) },
        GuidedDrive{ guided_drive_params(setup) },
        sim::MavlinkGuidedLink{ { .imu_mount = setup.plant.chassis.imu,
          .max_acceleration = setup.plant.longitudinal.max_acceleration,
          .max_deceleration = setup.plant.longitudinal.max_deceleration,
          .yaw_acceleration_time_constant = settings.simulation.yaw_acceleration_time_constant,
          .autopilot_clock = autopilot_clock } } };
      simulation.set_command_gate(command_gate_limits(setup, simulation.config().control_period));
      install_local_ground(simulation, settings);
      install_local_map(simulation, settings);
      install_zones(simulation, settings);
      install_ground_recorder(simulation, settings);
      return simulation;
    }
    AckermannSimulation simulation{ simulation_config(settings, setup),
      std::move(plant),
      std::move(controller),
      AckermannVehicle::GroundEstimator{ prediction_model(setup), ground_estimator_config<AckermannVehicle>(setup) } };
    simulation.set_command_gate(direct_gate_limits(setup, simulation.config().control_period));
    install_local_ground(simulation, settings);
    install_local_map(simulation, settings);
    install_zones(simulation, settings);
    install_ground_recorder(simulation, settings);
    return simulation;
  }
  const auto& setup = active_skid_steer_setup(settings);
  SkidSteerSimulation simulation{ simulation_config(settings, setup),
    SkidSteerPlant{ simulated_plant(setup), pose, active_terrain(settings), active_surface(settings) },
    SkidSteerVehicle::Controller{ prediction_model(setup), setup.mpc },
    SkidSteerVehicle::GroundEstimator{ prediction_model(setup), ground_estimator_config<SkidSteerVehicle>(setup) },
    SideSpeedDrive{ setup.drive } };
  install_local_ground(simulation, settings);
  install_local_map(simulation, settings);
  install_zones(simulation, settings);
  install_ground_recorder(simulation, settings);
  return simulation;
}

}// namespace app
