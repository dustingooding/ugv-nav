#pragma once

#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>
#include <vector>

#include "app/map_area.hpp"
#include "app/scenarios.hpp"
#include "app/simulation_fields.hpp"
#include "app/sensor_sets.hpp"
#include "app/surfaces.hpp"
#include "app/terrains.hpp"
#include "app/zone_sets.hpp"
#include "control/geodesy.hpp"
#include "control/ground_costmap.hpp"
#include "control/guided_drive.hpp"
#include "control/ground_recorder.hpp"
#include "control/local_ground.hpp"
#include "control/surface.hpp"
#include "costmap/learned_ground.hpp"
#include "control/terrain_aware_model.hpp"
#include "sim/autopilot_plant.hpp"
#include "sim/closed_loop_simulation.hpp"

namespace app {

using control::AckermannModel;
using control::GeodeticPosition;
using control::GroundCapability;
using control::GuidedDrive;
using control::GuidanceParams;
using control::HeightGrid;
using control::GroundEstimator;
using control::GroundEstimatorConfig;
using control::MpcConfig;
using control::MpcController;
using control::SkidSteerModel;
using control::SpeedProfileParams;
using control::SurfaceField;
using control::Terrain;
using control::TerrainAwareModel;
using control::SideSpeedDrive;
using control::SideSpeedDriveParams;
using control::VehicleState;
using sim::AckermannPlant;
using sim::AckermannPlantParams;
using sim::AutopilotPlant;
using sim::ClosedLoopSimulation;
using sim::SimulationConfig;
using sim::SkidSteerPlant;
using sim::SkidSteerPlantParams;

// The dynamics type of a vehicle: it selects the plant, the controller model and the knobs. A vehicle file names it.
enum class VehicleKind { ackermann, skid_steer };

auto to_string(VehicleKind kind) -> const char*;
// True for the vehicles that steer their front wheels.
auto is_ackermann(VehicleKind kind) -> bool;

// All settings for one vehicle: the kinematic model of the controller (its model of the geometry), the true plant,
// the MPC tuning, the ground estimator, the speed profile, the guidance settings and the drive interface for it. The
// controller knows the body of the plant (mass, rolling resistance, drag).
template<typename Model, typename PlantParams, typename DriveParams> struct VehicleSetup
{
  Model controller_model;
  PlantParams plant;
  // The values in which the simulated vehicle differs from `plant` (a document of the same shape, see simulated_plant).
  // Nothing but the simulation knows them. Empty: no difference.
  config::Json actual_plant = config::Json::object();
  MpcConfig mpc;
  GroundEstimatorConfig ground_estimator;// see ground_estimator_config
  SpeedProfileParams speed_profile;
  GuidanceParams guidance;
  DriveParams drive;
};

// How the controller drives an Ackermann vehicle: directly (drive and steering), or through an ArduRover autopilot in
// guided mode (speed and yaw-rate setpoints, see AutopilotPlant).
enum class AckermannDrive { direct, guided };

auto to_string(AckermannDrive drive) -> const char*;
auto parse_ackermann_drive(std::string_view text) -> std::optional<AckermannDrive>;

struct AckermannDriveParams
{
  AckermannDrive kind{ AckermannDrive::direct };
  bool has_autopilot{ false };// the vehicle carries an ArduRover autopilot, so it can drive guided
  // Overrides of the autopilot tuning that autopilot_params derives (an AutopilotParams document). Empty: no override.
  config::Json autopilot = config::Json::object();
};

using AckermannSetup = VehicleSetup<AckermannModel, AckermannPlantParams, AckermannDriveParams>;
using SkidSteerSetup = VehicleSetup<SkidSteerModel, SkidSteerPlantParams, SideSpeedDriveParams>;

// A named vehicle: its label for the UI and the setup of its dynamics type.
struct Vehicle
{
  std::string label;
  std::variant<AckermannSetup, SkidSteerSetup> setup;
};

auto kind_of(const Vehicle& vehicle) -> VehicleKind;

// When a headless heading and speed command passes: its final errors are within these values.
struct HeadlessCriteria
{
  double heading_tolerance{ 2.0 * std::numbers::pi / 180.0 };// [rad]
  double speed_tolerance{ 0.2 };// [m/s]
};

// Route search on the planner's map (see shape_route).
struct RouteSearchSettings
{
  double cost_penalty{ 2.0 };// a step over ground of the highest graded cost counts (1 + cost_penalty) times its length
  double waypoint_spacing{ 1.0 };// [m] between the waypoints that search puts on a leg
  // The share of its grip, drive and brakes that the vehicle keeps free on each searched pose (see
  // control::heading_check), 0 to 1. When no path has this margin, search tries again with none.
  double margin{ 0.4 };

  auto operator==(const RouteSearchSettings&) const -> bool = default;
};

// The planner's traversability map: the area of `map` that it covers, its cells and its costs.
// What the vehicle learns of the ground goes onto the planner's map: the readings of the controller (see
// control::GroundRecorder) fuse on a grid (see costmap::LearnedGround).
struct LearnedGroundSettings
{
  costmap::LearnedGroundParams map{};
  double stretch{ 0.5 };// [m] of drive that gives one reading of each kind
  double position_tolerance{ 0.05 };// [m] the standard deviation of the vehicle's position

  auto operator==(const LearnedGroundSettings&) const -> bool = default;
};

struct CostmapSettings
{
  double min_x{ -50.0 };// [m]
  double min_y{ -50.0 };
  double max_x{ 160.0 };
  double max_y{ 100.0 };
  double resolution{ 0.5 };// [m] the side of a cell
  MapAreaParams growth{};// how the planner's map grows past this area, to cover a route and the vehicle
  double local_size{ 60.0 };// [m] the side of the guidance's local map, a square that moves with the vehicle
  // The confidence of the terrain and the surface on the guidance's local map: how well the vehicle senses the ground
  // near it. Empty: the confidence of the presets, as on the planner's map.
  std::optional<double> local_confidence{};
  // [m] The planner keeps the vehicle outline this far from the edge of each zone. The guidance uses the edge itself.
  double zone_margin{ 1.0 };
  costmap::CostmapParams params{};
  control::GroundCostParams ground{};
  RouteSearchSettings search{};
  LearnedGroundSettings learned{};
};

// The settings of a session. load_settings (configuration.hpp) fills them from the configuration files.
struct AppSettings
{
  std::string vehicle;// name of the active vehicle in `vehicles`
  std::map<std::string, Vehicle> vehicles;
  std::vector<TerrainPreset> terrains;
  std::vector<SurfacePreset> surfaces;
  std::vector<Scenario> scenarios;
  std::vector<ZoneSet> zone_sets;
  std::vector<SensorSetPreset> sensor_sets;
  HeadlessCriteria headless{};
  CostmapSettings costmap{};
  // Shared timing and noise. The speed_profile and the guidance come from the active setup.
  SimulationConfig simulation{};
  double time_scale{ 1.0 };
  // Geodetic origin of the local east/north frame.
  GeodeticPosition datum{};
  std::string terrain;// name of a terrain preset
  double terrain_scale{ 1.0 };
  // When false, the controller predicts flat ground while the plant drives the real terrain.
  bool terrain_aware_prediction{ true };
  std::string surface;// name of a surface (friction) preset
  double surface_grip_scale{ 1.0 };// scales the grip of the full field (1 = as designed, lower = slicker)
  // The name of the surface preset that the planner's map holds, when the map is wrong: the plant drives `surface`, and
  // the vehicle learns the difference. Empty: the map holds `surface`.
  std::optional<std::string> map_surface;
  std::optional<std::string> zone_set;// name of a zone set. Empty: no zones.
  std::string sensor_set{ "perfect" };// name of a sensor set preset
  std::string visualizer_sensor_set{ "perfect" };// the sensor set that the visualizer starts with
  // Optional sampled elevation (a DEM) added to the named terrain preset. Null when not set.
  std::shared_ptr<const HeightGrid> elevation_samples;
};

// The active terrain: the named preset, scaled.
auto active_terrain(const AppSettings& settings) -> Terrain;
// The active surface friction field: the named preset with its grip scaled.
auto active_surface(const AppSettings& settings) -> SurfaceField;
// The surface that the planner's map and the plan of the vehicle hold: the map_surface preset, as designed, or the
// active surface.
auto mapped_surface(const AppSettings& settings) -> SurfaceField;
// The name of the preset of mapped_surface.
auto mapped_surface_name(const AppSettings& settings) -> const std::string&;
// The zones of the active zone set. None without one.
auto active_zones(const AppSettings& settings) -> std::vector<costmap::Zone>;
// The sensors of the active sensor set. The truth provider when the settings name no loaded sensor set.
auto active_sensor_set(const AppSettings& settings) -> control::SensorSet;

// The active vehicle. Throws std::out_of_range when the settings name no loaded vehicle.
template<typename Settings> auto active_vehicle(Settings& settings) -> auto&
{
  return settings.vehicles.at(settings.vehicle);
}

auto active_kind(const AppSettings& settings) -> VehicleKind;

// The setup of the active vehicle, which must be an Ackermann vehicle.
template<typename Settings> auto active_ackermann_setup(Settings& settings) -> auto&
{
  return std::get<AckermannSetup>(active_vehicle(settings).setup);
}

// The setup of the active vehicle, which must be a skid-steer.
template<typename Settings> auto active_skid_steer_setup(Settings& settings) -> auto&
{
  return std::get<SkidSteerSetup>(active_vehicle(settings).setup);
}

// Calls `function` with the setup of the active vehicle. All setups have the same member names, so generic code works.
template<typename Settings, typename Function> decltype(auto) with_active_setup(Settings& settings, Function&& function)
{
  return std::visit(std::forward<Function>(function), active_vehicle(settings).setup);
}

// The types of a vehicle with its drive: its setup, the plant, the control side and the simulation of both. The grip
// layout is that of its plant: axles or sides. A speed-driven vehicle has a drive that holds a speed, on its sides or
// behind an autopilot (see GroundEstimatorConfig::speed_driven).
struct AckermannVehicle
{
  using Setup = AckermannSetup;
  using GripLayout = control::AxleGripLayout;
  using Controller = MpcController<TerrainAwareModel<AckermannModel>>;
  using GroundEstimator = control::GroundEstimator<TerrainAwareModel<AckermannModel>>;
  using Drive = control::DirectDrive;
  using Simulation = ClosedLoopSimulation<AckermannPlant, Controller, GroundEstimator, Drive>;
  static constexpr bool speed_driven = control::HoldsSpeed<Drive>;
};

struct GuidedAckermannVehicle
{
  using Setup = AckermannSetup;
  using GripLayout = AckermannVehicle::GripLayout;
  using Controller = AckermannVehicle::Controller;
  using GroundEstimator = AckermannVehicle::GroundEstimator;
  using Drive = GuidedDrive;
  using Simulation = ClosedLoopSimulation<AutopilotPlant, Controller, GroundEstimator, Drive, sim::MavlinkGuidedLink>;
  static constexpr bool speed_driven = control::HoldsSpeed<Drive>;
};

struct SkidSteerVehicle
{
  using Setup = SkidSteerSetup;
  using GripLayout = control::SideGripLayout;
  using Controller = MpcController<TerrainAwareModel<SkidSteerModel>>;
  using GroundEstimator = control::GroundEstimator<TerrainAwareModel<SkidSteerModel>>;
  using Drive = SideSpeedDrive;
  using Simulation = ClosedLoopSimulation<SkidSteerPlant, Controller, GroundEstimator, Drive>;
  static constexpr bool speed_driven = control::HoldsSpeed<Drive>;
};

static_assert(not AckermannVehicle::speed_driven);
static_assert(GuidedAckermannVehicle::speed_driven);
static_assert(SkidSteerVehicle::speed_driven);

using AckermannSimulation = AckermannVehicle::Simulation;
using GuidedAckermannSimulation = GuidedAckermannVehicle::Simulation;
using SkidSteerSimulation = SkidSteerVehicle::Simulation;
using AnySimulation = std::variant<AckermannSimulation, GuidedAckermannSimulation, SkidSteerSimulation>;

// The vehicle type of a simulation.
template<typename Simulation> struct VehicleTypeOfSimulation;
template<> struct VehicleTypeOfSimulation<AckermannSimulation>
{
  using type = AckermannVehicle;
};
template<> struct VehicleTypeOfSimulation<GuidedAckermannSimulation>
{
  using type = GuidedAckermannVehicle;
};
template<> struct VehicleTypeOfSimulation<SkidSteerSimulation>
{
  using type = SkidSteerVehicle;
};
template<typename Simulation> using VehicleTypeOf = typename VehicleTypeOfSimulation<Simulation>::type;

// The simulated vehicle itself: the plant, or the vehicle behind the autopilot of a guided plant.
template<typename Simulation> auto vehicle_of(Simulation& simulation) -> auto&
{
  if constexpr (sim::HasAutopilot<std::remove_cvref_t<decltype(simulation.plant())>>) {
    return simulation.plant().vehicle();
  } else {
    return simulation.plant();
  }
}

// The label of the active vehicle and its drive, for reports: the vehicle kind, with _guided behind an autopilot.
auto vehicle_label(const AppSettings& settings) -> std::string;

// A vehicle and its drive as the operator selects them. A vehicle with an autopilot gives two choices.
struct VehicleChoice
{
  std::string name;// see vehicle_label
  std::string label;// for the UI
  std::string vehicle;
  AckermannDrive drive{ AckermannDrive::direct };
};

auto vehicle_choices(const AppSettings& settings) -> std::vector<VehicleChoice>;
// Makes the choice with this name active. False when there is none.
auto choose_vehicle(AppSettings& settings, std::string_view name) -> bool;

template<typename Simulation> auto setup_for(const AppSettings& settings) -> const auto&
{
  return std::get<typename VehicleTypeOf<Simulation>::Setup>(active_vehicle(settings).setup);
}

// The vehicle that the simulation drives: the plant of the setup, with the values of `actual_plant` over it.
template<typename Setup> auto simulated_plant(const Setup& setup)
{
  auto plant = setup.plant;
  config::read_onto(setup.actual_plant, plant, "actual_plant");
  return plant;
}

// Where the center of mass of the plant sits over its wheels or its sides.
inline auto tipping_geometry(const AckermannPlantParams& plant) -> control::TippingGeometry
{
  return control::tipping_geometry(plant.chassis, control::support_polygon(plant.axles));
}

inline auto tipping_geometry(const SkidSteerPlantParams& plant) -> control::TippingGeometry
{
  return control::tipping_geometry(plant.chassis, control::support_polygon(plant.sides));
}

template<typename Setup> auto simulation_config(const AppSettings& settings, const Setup& setup) -> SimulationConfig
{
  auto config = settings.simulation;
  config.speed_profile = setup.speed_profile;
  config.guidance = setup.guidance;
  // The measurement path has its own copy of the IMU mount and the GNSS antenna.
  config.imu_mount = setup.plant.chassis.imu;
  config.gnss_antenna = setup.plant.chassis.gnss_antenna;
  config.suspension = setup.plant.chassis.suspension;
  config.side_slip = setup.plant.chassis.side_slip;
  config.sensors = active_sensor_set(settings);
  config.full_drive = setup.plant.longitudinal.max_acceleration;
  // The planner holds the map. With terrain-aware prediction, the plan includes the grade and the grip and rolling
  // resistance of the surface, and the axle or side layout of the vehicle.
  if (settings.terrain_aware_prediction) {
    config.speed_profile.ground = GroundCapability{ .terrain = active_terrain(settings),
      .body = setup.plant.body,
      .limits = setup.plant.longitudinal,
      .surface = mapped_surface(settings),
      .drive_grip_margin = setup.mpc.grip_margin,
      .axles = setup.mpc.axle_grip,
      .sides = setup.ground_estimator.side_grip,
      .tipping = tipping_geometry(setup.plant) };
  }
  return config;
}

// The prediction model of the controller and the ground estimator: its kinematic model and the body of the plant, on a
// flat plane. The control runtime sets the grade of the estimate at each control cycle. The controller holds no terrain
// map.
template<typename Setup> auto prediction_model(const Setup& setup)
{
  return TerrainAwareModel{ .kinematics = setup.controller_model, .terrain = Terrain{}, .body = setup.plant.body };
}

// The ground estimator settings of a setup that drives as VehicleType. The limits and the axle layout are those of the
// MPC. The drive of the vehicle type tells whether the vehicle is speed-driven: the estimator then predicts with the
// drive that the sensor reads.
template<typename VehicleType>
auto ground_estimator_config(const typename VehicleType::Setup& setup) -> GroundEstimatorConfig
{
  auto config = setup.ground_estimator;
  config.longitudinal = setup.mpc.longitudinal;
  config.axle_grip = setup.mpc.axle_grip;
  config.speed_driven = VehicleType::speed_driven;
  return config;
}

// The autopilot settings of a guided Ackermann setup, tuned to its plant at the cruise speed of its speed profile.
inline auto autopilot_params(const AckermannSetup& setup) -> sim::AutopilotParams
{
  auto params = sim::tuned_autopilot(setup.plant, setup.speed_profile.cruise_speed);
  config::read_onto(setup.drive.autopilot, params, "drive.autopilot");
  return params;
}

// The leads of the guided drive that match the autopilot: the speed setpoint one time constant of the speed loop
// ahead, and the yaw-rate setpoint one steering lag ahead.
inline auto guided_drive_params(const AckermannSetup& setup) -> control::GuidedDriveParams
{
  const auto autopilot = autopilot_params(setup);
  return { .speed_lead = 1.0 / (autopilot.speed.p * setup.plant.longitudinal.max_acceleration),
    .yaw_rate_lead = setup.plant.steering_time_constant };
}

// The guidance's local traversability map: a square of local_size around `center`, on the same ground and cell size as
// the planner's map, with the active vehicle's ground cost layer and footprint. The ground has the local_confidence,
// when it is set. Empty when the planner has no ground map.
auto local_costmap_of(const AppSettings& settings, costmap::Point center) -> std::shared_ptr<costmap::Costmap>;

// Gives the guidance of the simulation its local traversability map, around the vehicle.
template<typename Simulation> void install_local_costmap(Simulation& simulation, const AppSettings& settings)
{
  const auto& pose = vehicle_of(simulation).state();
  simulation.set_local_costmap(local_costmap_of(settings, { .x = pose.x, .y = pose.y }));
}

// Gives the guidance of the simulation the active zones and the outline of the vehicle.
template<typename Simulation> void install_zones(Simulation& simulation, const AppSettings& settings)
{
  simulation.set_zones(active_zones(settings), control::footprint_of(setup_for<Simulation>(settings).plant.chassis));
}

// The ground recorder of the active vehicle: its grip and rolling resistance on good ground make the multipliers of the
// readings. Empty without terrain-aware prediction, where the learned load also holds the grade.
template<typename Setup>
auto ground_recorder_params(const AppSettings& settings, const Setup& setup) -> std::optional<control::GroundRecorderParams>
{
  if (not settings.terrain_aware_prediction) { return std::nullopt; }
  const auto& learned = settings.costmap.learned;
  return control::GroundRecorderParams{ .stretch = learned.stretch,
    .position_tolerance = learned.position_tolerance,
    .nominal_grip = setup.ground_estimator.grip.nominal,
    .rolling_load = setup.plant.body.rolling_resistance * control::standard_gravity };
}

// Gives the control runtime of the simulation its ground recorder (see ground_recorder_params).
template<typename Simulation> void install_ground_recorder(Simulation& simulation, const AppSettings& settings)
{
  simulation.set_ground_recorder(ground_recorder_params(settings, setup_for<Simulation>(settings)));
}

// Makes the controller and the ground estimator predict on the local ground of each estimate (grade anticipation with
// no map).
template<typename Simulation> void install_local_ground(Simulation& simulation, const AppSettings& settings)
{
  simulation.set_local_ground({ .terrain_aware = settings.terrain_aware_prediction });
}

// Applies the current settings to a running simulation of either type.
template<typename Simulation> void apply_settings(Simulation& simulation, const AppSettings& settings)
{
  using VehicleType = VehicleTypeOf<Simulation>;
  const auto& setup = setup_for<Simulation>(settings);
  simulation.set_config(simulation_config(settings, setup));
  vehicle_of(simulation).set_params(simulated_plant(setup));
  if constexpr (std::is_same_v<VehicleType, GuidedAckermannVehicle>) {
    simulation.plant().set_params(autopilot_params(setup));
    simulation.drive().set_params(guided_drive_params(setup));
  }
  if constexpr (std::is_same_v<VehicleType, SkidSteerVehicle>) { simulation.drive().set_params(setup.drive); }
  simulation.plant().set_terrain(active_terrain(settings));
  simulation.plant().set_surface(active_surface(settings));
  simulation.controller().set_model(prediction_model(setup));
  simulation.controller().set_config(setup.mpc);
  simulation.ground_estimator().set_model(prediction_model(setup));
  simulation.ground_estimator().set_config(ground_estimator_config<VehicleType>(setup));
  install_local_ground(simulation, settings);
  install_local_costmap(simulation, settings);
  install_zones(simulation, settings);
  install_ground_recorder(simulation, settings);
}

// Gives a running simulation the elevation of more ground around the same place. The heights where the vehicle is stay
// the same, so nothing else of the simulation changes, and the vehicle can drive on.
template<typename Simulation> void apply_elevation(Simulation& simulation, const AppSettings& settings)
{
  simulation.plant().extend_terrain(active_terrain(settings));
  install_local_costmap(simulation, settings);
}

// Builds a simulation of the active vehicle type of the settings, at rest at `pose`.
auto make_simulation(const AppSettings& settings, const VehicleState& pose) -> AnySimulation;

}// namespace app
