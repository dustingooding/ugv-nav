#include "app/app_settings.hpp"

#include <algorithm>
#include <stdexcept>
#include <type_traits>
#include <utility>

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

auto to_string(PlantModel model) -> const char* { return model == PlantModel::built_in ? "built_in" : "mujoco"; }

auto parse_plant_model(std::string_view text) -> std::optional<PlantModel>
{
  if (text == "built_in") { return PlantModel::built_in; }
  if (text == "mujoco") { return PlantModel::mujoco; }
  return std::nullopt;
}

namespace {
  auto choice_name(const std::string& vehicle, AckermannDrive drive, PlantModel plant) -> std::string
  {
    return vehicle + (drive == AckermannDrive::guided ? "_guided" : "") + (plant == PlantModel::mujoco ? "_mujoco" : "");
  }
}// namespace

auto vehicle_label(const AppSettings& settings) -> std::string
{
  const bool steers = is_ackermann(active_kind(settings));
  const auto drive = steers ? active_ackermann_setup(settings).drive.kind : AckermannDrive::direct;
  return choice_name(settings.vehicle, drive, settings.plant_model);
}

auto vehicle_choices(const AppSettings& settings) -> std::vector<VehicleChoice>
{
  std::vector<VehicleChoice> choices;
  for (const auto& [name, vehicle] : settings.vehicles) {
    const auto label = vehicle.label.empty() ? name : vehicle.label;
    const auto* setup = std::get_if<AckermannSetup>(&vehicle.setup);
    const bool guided = setup != nullptr and setup->drive.has_autopilot;
    for (const auto plant : { PlantModel::built_in, PlantModel::mujoco }) {
      if (plant == PlantModel::mujoco and not(setup != nullptr and setup->sprung_body)) { continue; }
      const std::string on_plant = plant == PlantModel::mujoco ? " (MuJoCo)" : "";
      choices.push_back({ .name = choice_name(name, AckermannDrive::direct, plant),
        .label = label + (guided ? " – Direct" : "") + on_plant,
        .vehicle = name,
        .drive = AckermannDrive::direct,
        .plant_model = plant });
      if (not guided) { continue; }
      choices.push_back({ .name = choice_name(name, AckermannDrive::guided, plant),
        .label = label + " – Guided" + on_plant,
        .vehicle = name,
        .drive = AckermannDrive::guided,
        .plant_model = plant });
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
  settings.plant_model = choice->plant_model;
  if (is_ackermann(active_kind(settings))) { active_ackermann_setup(settings).drive.kind = choice->drive; }
  return true;
}

namespace {
  // The autopilot starts before the companion, and its oscillator is off by a few parts per million.
  constexpr control::ClockModel autopilot_clock{ .offset = 18.0, .rate_error_ppm = 50.0 };

  // Gives the control side of a new simulation what it knows of the ground and the zones.
  template<typename Simulation> void install_world(Simulation& simulation, const AppSettings& settings)
  {
    install_local_ground(simulation, settings);
    install_local_map(simulation, settings);
    install_zones(simulation, settings);
    install_ground_recorder(simulation, settings);
  }

  template<typename Vehicle>
  auto make_vehicle(const AppSettings& settings, const AckermannSetup& setup, const VehicleState& pose) -> Vehicle
  {
    if constexpr (std::is_same_v<Vehicle, MujocoAckermannPlant>) {
      return { simulated_plant(setup), pose, active_terrain(settings), active_surface(settings), setup.sprung_body->wheels };
    } else {
      return { simulated_plant(setup), pose, active_terrain(settings), active_surface(settings) };
    }
  }

  template<typename Vehicle> auto make_direct(const AppSettings& settings, const VehicleState& pose) -> AnySimulation
  {
    using VehicleType = AckermannVehicleOn<Vehicle>;
    const auto& setup = setup_as<VehicleType>(settings);
    typename VehicleType::Simulation simulation{ simulation_config(settings, setup),
      make_vehicle<Vehicle>(settings, setup, pose),
      typename VehicleType::Controller{ prediction_model(setup), setup.mpc },
      typename VehicleType::GroundEstimator{ prediction_model(setup), ground_estimator_config<VehicleType>(setup) } };
    simulation.set_command_gate(direct_gate_limits(setup, simulation.config().control_period));
    install_world(simulation, settings);
    return simulation;
  }

  template<typename Vehicle> auto make_guided(const AppSettings& settings, const VehicleState& pose) -> AnySimulation
  {
    using VehicleType = GuidedAckermannVehicleOn<Vehicle>;
    const auto& setup = setup_as<VehicleType>(settings);
    typename VehicleType::Simulation simulation{ simulation_config(settings, setup),
      AutopilotPlant{ make_vehicle<Vehicle>(settings, setup, pose), autopilot_params(setup) },
      typename VehicleType::Controller{ prediction_model(setup), setup.mpc },
      typename VehicleType::GroundEstimator{ prediction_model(setup), ground_estimator_config<VehicleType>(setup) },
      GuidedDrive{ guided_drive_params(setup) },
      sim::MavlinkGuidedLink{ { .imu_mount = setup.plant.chassis.imu,
        .max_acceleration = setup.plant.longitudinal.max_acceleration,
        .max_deceleration = setup.plant.longitudinal.max_deceleration,
        .yaw_acceleration_time_constant = settings.simulation.yaw_acceleration_time_constant,
        .autopilot_clock = autopilot_clock } } };
    simulation.set_command_gate(command_gate_limits(setup, simulation.config().control_period));
    install_world(simulation, settings);
    return simulation;
  }

  template<typename Vehicle> auto make_ackermann(const AppSettings& settings, const VehicleState& pose) -> AnySimulation
  {
    const bool guided = active_ackermann_setup(settings).drive.kind == AckermannDrive::guided;
    return guided ? make_guided<Vehicle>(settings, pose) : make_direct<Vehicle>(settings, pose);
  }

  auto make_skid_steer(const AppSettings& settings, const VehicleState& pose) -> AnySimulation
  {
    const auto& setup = active_skid_steer_setup(settings);
    SkidSteerSimulation simulation{ simulation_config(settings, setup),
      SkidSteerPlant{ simulated_plant(setup), pose, active_terrain(settings), active_surface(settings) },
      SkidSteerVehicle::Controller{ prediction_model(setup), setup.mpc },
      SkidSteerVehicle::GroundEstimator{ prediction_model(setup), ground_estimator_config<SkidSteerVehicle>(setup) },
      SideSpeedDrive{ setup.drive } };
    install_world(simulation, settings);
    return simulation;
  }
}// namespace

auto on_sprung_body(AckermannSetup setup) -> AckermannSetup
{
  setup.plant.chassis.suspension.pitch_gradient = setup.sprung_body->pitch_gradient;
  setup.plant.chassis.suspension.roll_gradient = setup.sprung_body->roll_gradient;
  setup.ground_estimator.wheel_inertia_ratio = setup.plant.tires.wheel_inertia_ratio;
  setup.ground_estimator.rolling_resistance_in_wheels = true;
  setup.ground_estimator.air_drag = 0.5 * control::air_density * setup.plant.body.drag_area / setup.plant.body.mass;
  return setup;
}

auto make_simulation(const AppSettings& settings, const VehicleState& pose) -> AnySimulation
{
  const bool steers = is_ackermann(active_kind(settings));
  if (settings.plant_model == PlantModel::mujoco) {
    if (not steers or not active_ackermann_setup(settings).sprung_body) {
      throw std::invalid_argument("the plant mujoco needs a vehicle with a sprung_body section, for example f150 or x_maxx, not "
                                  + settings.vehicle);
    }
    return make_ackermann<MujocoAckermannPlant>(settings, pose);
  }
  return steers ? make_ackermann<AckermannPlant>(settings, pose) : make_skid_steer(settings, pose);
}

}// namespace app
