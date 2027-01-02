#pragma once

#include <algorithm>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>
#include <vector>

#include "app/scenarios.hpp"
#include "app/simulation_fields.hpp"
#include "app/sensor_sets.hpp"
#include "app/surfaces.hpp"
#include "app/terrains.hpp"
#include "app/zone_sets.hpp"
#include "control/estimate_switch.hpp"
#include "control/geodesy.hpp"
#include "control/ground_costmap.hpp"
#include "control/guided_drive.hpp"
#include "control/ground_recorder.hpp"
#include "control/local_ground.hpp"
#include "control/local_map.hpp"
#include "control/surface.hpp"
#include "costmap/learned_ground.hpp"
#include "control/terrain_aware_model.hpp"
#include "estimation/navigation_filter.hpp"
#include "planning/planner_world.hpp"
#include "sim/autopilot_plant.hpp"
#include "sim/closed_loop_simulation.hpp"
#include "sim/mujoco_ackermann_plant.hpp"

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
using sim::MujocoAckermannPlant;
using sim::SimulationConfig;
using sim::SkidSteerPlant;
using sim::SkidSteerPlantParams;

// The dynamics type of a vehicle: it selects the plant, the controller model and the knobs. A vehicle file names it.
enum class VehicleKind { ackermann, skid_steer };

auto to_string(VehicleKind kind) -> const char*;
// True for the vehicles that steer their front wheels.
auto is_ackermann(VehicleKind kind) -> bool;

// What moves the simulated vehicle: the built-in rigid body on the ground, or a body on sprung wheels in MuJoCo.
enum class PlantModel { built_in, mujoco };

auto to_string(PlantModel model) -> const char*;
auto parse_plant_model(std::string_view text) -> std::optional<PlantModel>;

// What a vehicle on MuJoCo has beyond its plant section.
struct SprungBody
{
  // [rad per m/s²] How far the body leans on its springs, for the control side, in place of the gradients of the plant.
  double pitch_gradient{};
  double roll_gradient{};
  sim::SprungWheelParams wheels{};
};

// How the vehicle estimates its own state: which readings its navigation filter trusts, and when the filter of the
// autopilot takes over.
struct StateEstimatorSettings
{
  estimation::NavigationFilterTuning filter{};
  control::EstimateSwitchParams backup_switch{};
};

// The local map of the guidance for this vehicle.
struct LocalMapSettings
{
  std::optional<double> resolution{};// [m] the side of a cell. Empty: that of the planner's map.
  std::optional<double> size{};// [m] the side of the square around the vehicle. Empty: CostmapSettings::local_size.
};

// All settings for one vehicle: the kinematic model of the controller (its model of the geometry), the true plant,
// the MPC tuning, the ground estimator, the state estimator, the speed profile, the guidance settings and the drive interface for it. The
// controller knows the body of the plant (mass, rolling resistance, drag).
template<typename Model, typename PlantParams, typename DriveParams> struct VehicleSetup
{
  Model controller_model;
  PlantParams plant;
  // The values in which the simulated vehicle differs from `plant` (a document of the same shape, see simulated_plant).
  // Nothing but the simulation knows them. Empty: no difference.
  config::Json actual_plant = config::Json::object();
  std::optional<SprungBody> sprung_body;// empty: the vehicle does not drive on MuJoCo
  MpcConfig mpc;
  GroundEstimatorConfig ground_estimator;// see ground_estimator_config
  StateEstimatorSettings state_estimator;
  SpeedProfileParams speed_profile;
  GuidanceParams guidance;
  LocalMapSettings local_map;
  DriveParams drive;
};

// How the controller drives an Ackermann vehicle: directly (drive and steering), or through an ArduRover autopilot in
// guided mode (speed and yaw-rate setpoints, see AutopilotPlant).
enum class AckermannDrive { direct, guided };

auto to_string(AckermannDrive drive) -> const char*;
auto parse_ackermann_drive(std::string_view text) -> std::optional<AckermannDrive>;

// The values of the command gate that the vehicle file sets. command_gate_limits derives the rest.
struct CommandGateTuning
{
  double most_yaw_acceleration{ 15.0 };// [rad/s²]
  double command_timeout{ 0.3 };// [s]
};

// The values of the direct gate that the vehicle file sets. direct_gate_limits derives the rest.
struct DirectGateTuning
{
  double turn_rate_margin{ 1.5 };// the most change of the commanded turn, as a multiple of the most steering rate
  double speed_allowance{ 0.3 };// [m/s]
  double speed_gain{ 2.0 };// [1/s]
  double timeout{ 0.3 };// [s]
};

struct AckermannDriveParams
{
  AckermannDrive kind{ AckermannDrive::direct };
  bool has_autopilot{ false };// the vehicle carries an ArduRover autopilot, so it can drive guided
  // Overrides of the autopilot tuning that autopilot_params derives (an AutopilotParams document). Empty: no override.
  config::Json autopilot = config::Json::object();
  CommandGateTuning command_gate{};// before the autopilot
  DirectGateTuning direct_gate{};// before the actuators in direct drive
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

// What the vehicle learns of the ground goes onto the planner's map: the readings of the controller (see
// control::GroundRecorder) fuse on a grid (see costmap::LearnedGround).
struct LearnedGroundSettings
{
  costmap::LearnedGroundParams map{};
  double stretch{ 0.5 };// [m] of drive that gives one reading of each kind
  double position_tolerance{ 0.05 };// [m] the standard deviation of the vehicle's position

  auto operator==(const LearnedGroundSettings&) const -> bool = default;
};

// How the vehicle senses the terrain and the surface around it, for the guidance's local map.
struct SensingSettings
{
  // false: the local map holds only what the planner sends and what the vehicle learns. Empty: as the active sensor set
  // states.
  std::optional<bool> enabled{};
  double range{ 45.0 };// [m]
  // The confidence of what it senses. Empty: the confidence of the presets, as on the planner's map.
  std::optional<double> confidence{};
};

// The traversability maps of the planner and of the guidance.
struct CostmapSettings
{
  planning::PlannerMapSettings planner{};
  double local_size{ 60.0 };// [m] the side of the guidance's local map, a square that moves with the vehicle
  SensingSettings sensing{};
  LearnedGroundSettings learned{};
};

// The settings of a session. load_settings (configuration.hpp) fills them from the configuration files.
struct AppSettings
{
  std::string vehicle;// name of the active vehicle in `vehicles`
  std::map<std::string, Vehicle> vehicles;
  PlantModel plant_model{ PlantModel::built_in };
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
// Whether the vehicle senses the ground around it: as the sensing settings say, or else as the active sensor set states.
// The truth provider senses it.
auto senses_ground(const AppSettings& settings) -> bool;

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
template<typename Vehicle> struct AckermannVehicleOn
{
  using Setup = AckermannSetup;
  using Plant = Vehicle;
  using GripLayout = control::AxleGripLayout;
  using Controller = MpcController<TerrainAwareModel<AckermannModel>>;
  using GroundEstimator = control::GroundEstimator<TerrainAwareModel<AckermannModel>>;
  using Drive = control::DirectDrive;
  using Simulation = ClosedLoopSimulation<Plant, Controller, GroundEstimator, Drive>;
  static constexpr bool speed_driven = control::HoldsSpeed<Drive>;
  static constexpr bool behind_autopilot = false;
  static constexpr bool has_sprung_body = std::is_same_v<Vehicle, MujocoAckermannPlant>;
};

template<typename Vehicle> struct GuidedAckermannVehicleOn
{
  using Setup = AckermannSetup;
  using Plant = AutopilotPlant<Vehicle>;
  using GripLayout = control::AxleGripLayout;
  using Controller = typename AckermannVehicleOn<Vehicle>::Controller;
  using GroundEstimator = typename AckermannVehicleOn<Vehicle>::GroundEstimator;
  using Drive = GuidedDrive;
  using Simulation = ClosedLoopSimulation<Plant, Controller, GroundEstimator, Drive, sim::MavlinkGuidedLink>;
  static constexpr bool speed_driven = control::HoldsSpeed<Drive>;
  static constexpr bool behind_autopilot = true;
  static constexpr bool has_sprung_body = std::is_same_v<Vehicle, MujocoAckermannPlant>;
};

using AckermannVehicle = AckermannVehicleOn<AckermannPlant>;
using GuidedAckermannVehicle = GuidedAckermannVehicleOn<AckermannPlant>;
using MujocoAckermannVehicle = AckermannVehicleOn<MujocoAckermannPlant>;
using GuidedMujocoAckermannVehicle = GuidedAckermannVehicleOn<MujocoAckermannPlant>;

struct SkidSteerVehicle
{
  using Setup = SkidSteerSetup;
  using Plant = SkidSteerPlant;
  using GripLayout = control::SideGripLayout;
  using Controller = MpcController<TerrainAwareModel<SkidSteerModel>>;
  using GroundEstimator = control::GroundEstimator<TerrainAwareModel<SkidSteerModel>>;
  using Drive = SideSpeedDrive;
  using Simulation = ClosedLoopSimulation<Plant, Controller, GroundEstimator, Drive>;
  static constexpr bool speed_driven = control::HoldsSpeed<Drive>;
  static constexpr bool has_sprung_body = false;
};

static_assert(not AckermannVehicle::speed_driven);
static_assert(GuidedAckermannVehicle::speed_driven);
static_assert(SkidSteerVehicle::speed_driven);

using AckermannSimulation = AckermannVehicle::Simulation;
using GuidedAckermannSimulation = GuidedAckermannVehicle::Simulation;
using MujocoAckermannSimulation = MujocoAckermannVehicle::Simulation;
using GuidedMujocoAckermannSimulation = GuidedMujocoAckermannVehicle::Simulation;
using SkidSteerSimulation = SkidSteerVehicle::Simulation;
using AnySimulation = std::variant<AckermannSimulation,
  GuidedAckermannSimulation,
  MujocoAckermannSimulation,
  GuidedMujocoAckermannSimulation,
  SkidSteerSimulation>;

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
template<> struct VehicleTypeOfSimulation<MujocoAckermannSimulation>
{
  using type = MujocoAckermannVehicle;
};
template<> struct VehicleTypeOfSimulation<GuidedMujocoAckermannSimulation>
{
  using type = GuidedMujocoAckermannVehicle;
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

// Whether the simulated vehicle lies on its side or its roof. A plant that cannot tip never does.
template<typename Simulation> auto rolled_over(const Simulation& simulation) -> bool
{
  if constexpr (sim::CanRollOver<std::remove_cvref_t<decltype(vehicle_of(simulation))>>) {
    return vehicle_of(simulation).rolled_over();
  } else {
    return false;
  }
}

// The label of the active vehicle with its drive and its plant, for reports: its name, with _guided behind an autopilot,
// and with _mujoco on MuJoCo.
auto vehicle_label(const AppSettings& settings) -> std::string;

// A vehicle, its drive and its plant as the operator selects them. A vehicle with an autopilot gives a choice for each
// drive, and one with a sprung body gives them again on MuJoCo.
struct VehicleChoice
{
  std::string name;// see vehicle_label
  std::string label;// for the UI
  std::string vehicle;
  AckermannDrive drive{ AckermannDrive::direct };
  PlantModel plant_model{ PlantModel::built_in };
};

auto vehicle_choices(const AppSettings& settings) -> std::vector<VehicleChoice>;
// Makes the choice with this name active. False when there is none.
auto choose_vehicle(AppSettings& settings, std::string_view name) -> bool;

// The setup with what the control side must know of the body on MuJoCo. That body leans by its own gradients. Its wheels
// take a part of the motor drive when it accelerates, and those of the built-in plant take it only when they slip. The
// rolling resistance slows its wheels, and with the built-in plant it slows the body.
auto on_sprung_body(AckermannSetup setup) -> AckermannSetup;

// The setup of the active vehicle as VehicleType drives it: a reference into the settings, or a value on MuJoCo.
template<typename VehicleType> auto setup_as(const AppSettings& settings) -> decltype(auto)
{
  const auto& setup = std::get<typename VehicleType::Setup>(active_vehicle(settings).setup);
  if constexpr (VehicleType::has_sprung_body) {
    return on_sprung_body(setup);
  } else {
    return (setup);
  }
}

template<typename Simulation> auto setup_for(const AppSettings& settings) -> decltype(auto)
{
  return setup_as<VehicleTypeOf<Simulation>>(settings);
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
  config.speed_profile.max_reverse_speed = setup.plant.longitudinal.max_reverse_speed;
  config.guidance = setup.guidance;
  // The measurement path has its own copy of the IMU mount and the GNSS antenna.
  config.imu_mount = setup.plant.chassis.imu;
  config.gnss_antenna = setup.plant.chassis.gnss_antenna;
  config.suspension = setup.plant.chassis.suspension;
  config.slip = setup.plant.chassis.slip;
  config.filter_tuning = setup.state_estimator.filter;
  config.estimate_switch = setup.state_estimator.backup_switch;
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

// The limits of the command gate before the autopilot, which has its steps `period` [s] apart: the cruise speed in
// each direction and the stop of the speed profile, and the most yaw rate of the autopilot. So a command that the
// autopilot takes in full passes unchanged.
inline auto command_gate_limits(const AckermannSetup& setup, double period) -> control::CommandGateLimits
{
  const double autopilot_yaw_rate = autopilot_params(setup).turn_rate_max;
  // Zero turns the limit of the autopilot off, and then its default counts.
  const double cruise_speed = setup.speed_profile.cruise_speed;
  return { .most_speed = cruise_speed,
    .most_reverse_speed = std::min(cruise_speed, setup.plant.longitudinal.max_reverse_speed),
    .most_yaw_rate = autopilot_yaw_rate > 0.0 ? autopilot_yaw_rate : sim::AutopilotParams{}.turn_rate_max,
    .most_yaw_acceleration = setup.drive.command_gate.most_yaw_acceleration,
    .stop_deceleration = setup.speed_profile.max_deceleration,
    .command_timeout = setup.drive.command_gate.command_timeout,
    .period = period };
}

// The limits of the direct gate before the actuators, which has its steps `period` [s] apart: what the drive, the brakes and
// the steering of the vehicle can do, and the stop of the speed profile.
inline auto direct_gate_limits(const AckermannSetup& setup, double period) -> control::DirectGateLimits
{
  const auto& tuning = setup.drive.direct_gate;
  return { .most_drive = setup.plant.longitudinal.max_acceleration,
    .most_braking = setup.plant.longitudinal.max_deceleration,
    .most_turn = setup.plant.steering.max_steering_angle,
    .most_turn_rate = tuning.turn_rate_margin * setup.plant.steering.max_steering_rate,
    .stop_deceleration = setup.speed_profile.max_deceleration,
    .speed_allowance = tuning.speed_allowance,
    .speed_gain = tuning.speed_gain,
    .rest_speed = setup.guidance.stopped_speed,
    .timeout = tuning.timeout,
    .period = period };
}

// What the planner builds its map from, for the active vehicle on the ground of the session: the active terrain and the
// mapped surface (see mapped_surface), with the confidence of their presets, and the active zones. Without terrain-aware
// prediction, no ground is known.
auto planner_world(const AppSettings& settings) -> planning::PlannerWorld;

// The local traversability map of the control side: a square of local_size around `place`, with the cell size, the cost
// parameters and the learning parameters of the planner's map, for the active vehicle. It senses the ground of the session
// as the sensing settings say, from the vehicle's `odom` at `odom_on_ground` (see ClosedLoopSimulation::odom_on_ground).
// It has no snapshot of the planner and has learned nothing. Empty when the planner has no ground map.
auto local_map_of(const AppSettings& settings,
  costmap::Point place,
  std::shared_ptr<const control::FrameTransform> odom_on_ground) -> std::optional<control::LocalMap>;

// Gives the control side of the simulation a new local traversability map, around the vehicle. What the vehicle learned
// goes with the map before.
template<typename Simulation> void install_local_map(Simulation& simulation, const AppSettings& settings)
{
  const auto& pose = vehicle_of(simulation).state();
  simulation.set_local_map(local_map_of(settings, { .x = pose.x, .y = pose.y }, simulation.odom_on_ground()));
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
  if constexpr (std::is_same_v<VehicleType, SkidSteerVehicle>) {
    simulation.drive().set_params(setup.drive);
  } else if constexpr (VehicleType::behind_autopilot) {
    simulation.plant().set_params(autopilot_params(setup));
    simulation.drive().set_params(guided_drive_params(setup));
    simulation.set_command_gate(command_gate_limits(setup, simulation.config().control_period));
  } else {
    simulation.set_command_gate(direct_gate_limits(setup, simulation.config().control_period));
  }
  simulation.plant().set_terrain(active_terrain(settings));
  simulation.plant().set_surface(active_surface(settings));
  simulation.controller().set_model(prediction_model(setup));
  simulation.controller().set_config(setup.mpc);
  simulation.ground_estimator().set_model(prediction_model(setup));
  simulation.ground_estimator().set_config(ground_estimator_config<VehicleType>(setup));
  install_local_ground(simulation, settings);
  install_local_map(simulation, settings);
  install_zones(simulation, settings);
  install_ground_recorder(simulation, settings);
}

// Gives a running simulation the elevation of more ground around the same place. The heights where the vehicle is stay
// the same, so nothing else of the simulation changes, and the vehicle can drive on.
template<typename Simulation> void apply_elevation(Simulation& simulation, const AppSettings& settings)
{
  simulation.plant().extend_terrain(active_terrain(settings));
  install_local_map(simulation, settings);
}

// Builds a simulation of the active vehicle type of the settings, at rest at `pose`. Throws std::invalid_argument when the
// settings want MuJoCo and the vehicle states no sprung body.
auto make_simulation(const AppSettings& settings, const VehicleState& pose) -> AnySimulation;

}// namespace app
