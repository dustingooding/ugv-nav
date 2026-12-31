#include "app/configuration.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <string_view>

#include "app/simulation_fields.hpp"
#include "config/document.hpp"
#include "config/estimation_fields.hpp"
#include "config/sensor_fields.hpp"

namespace app {

// The document of a scenario file: the waypoint file format in the map frame, with a description.
struct ScenarioDocument
{
  std::string description;
  bool closed{ false };
  std::vector<Waypoint> points;
};

// The document of a zone set file.
struct ZoneSetDocument
{
  std::string description;
  std::vector<costmap::Zone> zones;
};

}// namespace app

namespace config {

template<> struct EnumNames<app::AckermannDrive>
{
  static constexpr std::array names{ std::pair{ app::AckermannDrive::direct, std::string_view{ "direct" } },
    std::pair{ app::AckermannDrive::guided, std::string_view{ "guided" } } };
};

template<> struct EnumNames<app::PlantModel>
{
  static constexpr std::array names{ std::pair{ app::PlantModel::built_in, std::string_view{ "built_in" } },
    std::pair{ app::PlantModel::mujoco, std::string_view{ "mujoco" } } };
};

template<typename Visitor> void describe(Visitor& visitor, app::SprungBody& body)
{
  visitor.field("pitch_gradient", body.pitch_gradient);
  visitor.field("roll_gradient", body.roll_gradient);
  visitor.field("wheels", body.wheels);
}

template<typename Visitor> void describe(Visitor& visitor, app::CommandGateTuning& gate)
{
  visitor.field("most_yaw_acceleration", gate.most_yaw_acceleration);
  visitor.field("command_timeout", gate.command_timeout);
}

template<typename Visitor> void describe(Visitor& visitor, app::DirectGateTuning& gate)
{
  visitor.field("turn_rate_margin", gate.turn_rate_margin);
  visitor.field("speed_allowance", gate.speed_allowance);
  visitor.field("speed_gain", gate.speed_gain);
  visitor.field("timeout", gate.timeout);
}

template<typename Visitor> void describe(Visitor& visitor, app::AckermannDriveParams& drive)
{
  visitor.field("kind", drive.kind);
  visitor.field("has_autopilot", drive.has_autopilot);
  visitor.field("autopilot", drive.autopilot);
  visitor.field("command_gate", drive.command_gate);
  visitor.field("direct_gate", drive.direct_gate);
}

template<typename Visitor> void describe(Visitor& visitor, app::StateEstimatorSettings& estimator)
{
  visitor.field("filter", estimator.filter);
  visitor.field("backup_switch", estimator.backup_switch);
}

template<> struct EnumNames<costmap::ZoneKind>
{
  static constexpr std::array names{ std::pair{ costmap::ZoneKind::keep_out, std::string_view{ "keep_out" } },
    std::pair{ costmap::ZoneKind::keep_in, std::string_view{ "keep_in" } } };
};

// A point of the map frame as [x, y] [m].
template<> struct Codec<costmap::Point>
{
  static void read(const Json& document, costmap::Point& value, const std::string& path)
  {
    Eigen::Vector2d point{ value.x, value.y };
    Codec<Eigen::Vector2d>::read(document, point, path);
    value = { .x = point.x(), .y = point.y() };
  }
  static auto write(const costmap::Point& value) -> Json { return Json::array({ value.x, value.y }); }
};

template<typename Visitor> void describe(Visitor& visitor, costmap::Zone& zone)
{
  visitor.field("name", zone.name);
  visitor.field("kind", zone.kind);
  visitor.field("boundary", zone.boundary);
}

template<typename Visitor> void describe(Visitor& visitor, app::ZoneSetDocument& zone_set)
{
  visitor.field("description", zone_set.description);
  visitor.field("zones", zone_set.zones);
}

// A geodetic position as [latitude, longitude] [deg].
template<> struct Codec<control::GeodeticPosition>
{
  static void read(const Json& document, control::GeodeticPosition& value, const std::string& path)
  {
    if (not document.is_array() or document.size() != 2) {
      throw ConfigError(display_path(path) + ": expected [latitude, longitude], found " + document.dump());
    }
    control::GeodeticPosition position;
    Codec<double>::read(document[0], position.latitude_deg, element_path(path, 0));
    Codec<double>::read(document[1], position.longitude_deg, element_path(path, 1));
    if (not(std::abs(position.latitude_deg) <= 90.0) or not(std::abs(position.longitude_deg) <= 180.0)) {
      throw ConfigError(display_path(path) + ": out of range, found " + document.dump());
    }
    value = position;
  }
  static auto write(const control::GeodeticPosition& value) -> Json
  {
    return Json::array({ value.latitude_deg, value.longitude_deg });
  }
};

template<typename Visitor> void describe(Visitor& visitor, app::HeadlessCriteria& criteria)
{
  visitor.field("heading_tolerance", criteria.heading_tolerance);
  visitor.field("speed_tolerance", criteria.speed_tolerance);
}

template<typename Visitor> void describe(Visitor& visitor, planning::RouteSearchSettings& search)
{
  visitor.field("cost_penalty", search.cost_penalty);
  visitor.field("waypoint_spacing", search.waypoint_spacing);
  visitor.field("margin", search.margin);
}

template<typename Visitor> void describe(Visitor& visitor, app::LearnedGroundSettings& learned)
{
  visitor.field("grip_spread", learned.map.grip_spread);
  visitor.field("drag_spread", learned.map.drag_spread);
  visitor.field("least_presence", learned.map.least_presence);
  visitor.field("stretch", learned.stretch);
  visitor.field("position_tolerance", learned.position_tolerance);
}

template<typename Visitor> void describe(Visitor& visitor, planning::MapAreaParams& growth)
{
  visitor.field("margin", growth.margin);
  visitor.field("clearance", growth.clearance);
  visitor.field("largest_box", growth.largest_box);
}

template<typename Visitor> void describe(Visitor& visitor, app::LocalMapSettings& local_map)
{
  visitor.field("resolution", local_map.resolution);
  visitor.field("size", local_map.size);
}

template<typename Visitor> void describe(Visitor& visitor, app::SensingSettings& sensing)
{
  visitor.field("enabled", sensing.enabled);
  visitor.field("range", sensing.range);
  visitor.field("confidence", sensing.confidence);
}

// The cost layers flatten into the costmap section: its area and cells, the costmap's own parameters, and "ground".
template<typename Visitor> void describe(Visitor& visitor, app::CostmapSettings& settings)
{
  visitor.field("min_x", settings.planner.min_x);
  visitor.field("min_y", settings.planner.min_y);
  visitor.field("max_x", settings.planner.max_x);
  visitor.field("max_y", settings.planner.max_y);
  visitor.field("resolution", settings.planner.resolution);
  visitor.field("growth", settings.planner.growth);
  visitor.field("local_size", settings.local_size);
  visitor.field("sensing", settings.sensing);
  visitor.field("zone_margin", settings.planner.zone_margin);
  describe(visitor, settings.planner.params);
  visitor.field("ground", settings.planner.ground);
  visitor.field("search", settings.planner.search);
  visitor.field("learned", settings.learned);
}

template<typename Visitor> void describe(Visitor& visitor, app::ScenarioDocument& scenario)
{
  visitor.field("description", scenario.description);
  visitor.field("closed", scenario.closed);
  visitor.field("points", scenario.points);
}

}// namespace config

namespace app {

using config::ConfigError;
using config::Json;
using config::member_path;

namespace {
  constexpr std::string_view settings_file = "settings.json";
  constexpr std::array preset_directories{ std::string_view{ "vehicles" },
    std::string_view{ "terrains" },
    std::string_view{ "surfaces" },
    std::string_view{ "scenarios" },
    std::string_view{ "zone_sets" },
    std::string_view{ "sensor_sets" } };
  // The rejoining turns of an Ackermann vehicle use this fraction of full lock, which leaves the controller room to
  // correct.
  constexpr double rejoin_lock_fraction = 0.8;

  void require_object(const Json& document, const std::string& path)
  {
    if (not document.is_object()) {
      throw ConfigError(config::display_path(path) + ": expected an object, found " + config::type_name(document));
    }
  }

  void refuse_other_keys(const Json& document, std::initializer_list<std::string_view> allowed, const std::string& path)
  {
    for (const auto& [key, value] : document.items()) {
      if (std::ranges::find(allowed, key) == allowed.end()) {
        throw ConfigError(config::display_path(member_path(path, key)) + ": unknown key");
      }
    }
  }

  // Reads the member `key` of `document` onto `value` when the document has it.
  template<typename T> void read_member(const Json& document, std::string_view key, T& value, const std::string& path)
  {
    const auto found = document.find(key);
    if (found != document.end()) { config::read_onto(*found, value, member_path(path, key)); }
  }

  void require_positive(const std::optional<double>& value, const std::string& path)
  {
    if (value and *value <= 0.0) { throw ConfigError(path + ": expected more than 0"); }
  }

  // The document of a terrain or surface preset without the members of the preset itself.
  auto without_preset_members(Json document) -> Json
  {
    if (document.is_object()) {
      document.erase("description");
      document.erase("confidence");
    }
    return document;
  }

  // The confidence of a preset's map, from 0 to 1.
  auto read_confidence(const Json& document, const std::string& path) -> double
  {
    double confidence = 0.6;
    read_member(document, "confidence", confidence, path);
    if (confidence < 0.0 or confidence > 1.0) {
      throw ConfigError(member_path(path, "confidence") + ": expected a value from 0 to 1, found " + std::to_string(confidence));
    }
    return confidence;
  }

  auto derived_model(const AckermannPlantParams& plant) -> AckermannModel
  {
    return AckermannModel{ .wheelbase = control::wheelbase(plant.axles),
      .max_steering_angle = plant.steering.max_steering_angle,
      .max_steering_rate = plant.steering.max_steering_rate };
  }

  auto derived_model(const SkidSteerPlantParams& plant) -> SkidSteerModel
  {
    SkidSteerModel model;
    model.track_width = control::track_width(plant.sides);
    model.max_side_speed = plant.limits.max_side_speed;
    model.max_yaw_rate = plant.limits.max_yaw_rate;
    return model;
  }

  auto derived_mpc(const AckermannPlantParams& plant) -> MpcConfig
  {
    MpcConfig mpc;
    mpc.longitudinal = plant.longitudinal;
    mpc.axle_grip = control::AxleGripLayout{ .chassis = plant.chassis,
      .axles = plant.axles,
      .mass = plant.body.mass,
      .drivetrain = plant.drivetrain,
      .front_brake_share = plant.front_brake_share };
    return mpc;
  }

  auto derived_mpc(const SkidSteerPlantParams& plant) -> MpcConfig
  {
    MpcConfig mpc;
    mpc.longitudinal = plant.longitudinal;
    return mpc;
  }

  auto derived_ground_estimator(const AckermannPlantParams& plant) -> GroundEstimatorConfig
  {
    GroundEstimatorConfig estimator;
    estimator.grip.nominal = plant.body.traction_coefficient * control::standard_gravity;
    estimator.grip.tire_stiffness = plant.tires.longitudinal_stiffness;
    estimator.slip_angle.cornering_stiffness = plant.tires.cornering_stiffness;
    return estimator;
  }

  auto derived_ground_estimator(const SkidSteerPlantParams& plant) -> GroundEstimatorConfig
  {
    GroundEstimatorConfig estimator;
    estimator.grip.nominal = plant.body.traction_coefficient * control::standard_gravity;
    estimator.grip.tire_stiffness = plant.traction.longitudinal_stiffness;
    estimator.side_grip = control::SideGripLayout{ .chassis = plant.chassis,
      .sides = plant.sides,
      .mass = plant.body.mass,
      .cornering_stiffness = plant.traction.cornering_stiffness };
    return estimator;
  }

  auto derived_speed_profile(const AckermannModel& model) -> SpeedProfileParams
  {
    SpeedProfileParams profile;
    profile.turning_radius = model.wheelbase / std::tan(rejoin_lock_fraction * model.max_steering_angle);
    profile.min_turning_radius = model.wheelbase / std::tan(model.max_steering_angle);
    return profile;
  }

  auto derived_speed_profile(const SkidSteerModel&) -> SpeedProfileParams { return SpeedProfileParams{}; }

  // The grip layout of the vehicle type comes from its plant. The layout of the other type has no meaning for it.
  template<typename VehicleType>
  void refuse_other_layout(const typename VehicleType::Setup& setup, const std::string& path)
  {
    if constexpr (std::is_same_v<typename VehicleType::GripLayout, control::AxleGripLayout>) {
      if (setup.ground_estimator.side_grip) {
        throw ConfigError(
          member_path(member_path(path, "ground_estimator"), "side_grip") + ": the vehicle has axles, not sides");
      }
    } else {
      if (setup.mpc.axle_grip) {
        throw ConfigError(member_path(member_path(path, "mpc"), "axle_grip") + ": the vehicle has sides, not axles");
      }
    }
  }

  // Refuses a bad value now, not when the simulation starts. The simulated sensors sit at the mounts of the plant section
  // and lean on its suspension, so a difference there has no effect.
  template<typename Setup> void read_actual_plant(const Json& document, Setup& setup, const std::string& path)
  {
    const auto found = document.find("actual_plant");
    if (found == document.end()) { return; }
    const auto section = member_path(path, "actual_plant");
    require_object(*found, section);
    if (const auto chassis = found->find("chassis"); chassis != found->end()) {
      refuse_other_keys(*chassis, { "center_of_mass", "inertia" }, member_path(section, "chassis"));
    }
    auto plant = setup.plant;
    config::read_onto(*found, plant, section);
    setup.actual_plant = *found;
  }

  template<typename VehicleType>
  auto resolve_setup(const Json& document, const std::string& path) -> typename VehicleType::Setup
  {
    using Setup = typename VehicleType::Setup;
    Setup setup{};
    read_member(document, "plant", setup.plant, path);
    read_actual_plant(document, setup, path);
    setup.controller_model = derived_model(setup.plant);
    read_member(document, "model", setup.controller_model, path);
    setup.mpc = derived_mpc(setup.plant);
    read_member(document, "mpc", setup.mpc, path);
    setup.ground_estimator = derived_ground_estimator(setup.plant);
    read_member(document, "ground_estimator", setup.ground_estimator, path);
    refuse_other_layout<VehicleType>(setup, path);
    read_member(document, "state_estimator", setup.state_estimator, path);
    read_member(document, "guidance", setup.guidance, path);
    read_member(document, "local_map", setup.local_map, path);
    require_positive(setup.local_map.resolution, member_path(member_path(path, "local_map"), "resolution"));
    require_positive(setup.local_map.size, member_path(member_path(path, "local_map"), "size"));
    setup.speed_profile = derived_speed_profile(setup.controller_model);
    setup.speed_profile.turn_tolerance = setup.guidance.waypoint_tolerance;
    read_member(document, "speed_profile", setup.speed_profile, path);
    read_member(document, "drive", setup.drive, path);
    if constexpr (std::is_same_v<Setup, AckermannSetup>) {
      read_member(document, "sprung_body", setup.sprung_body, path);
      if (setup.drive.kind == AckermannDrive::guided and not setup.drive.has_autopilot) {
        throw ConfigError(member_path(member_path(path, "drive"), "kind") + ": guided needs a vehicle with an autopilot");
      }
      // Refuses a bad override now, not when the vehicle first drives guided.
      sim::AutopilotParams autopilot;
      config::read_onto(setup.drive.autopilot, autopilot, member_path(member_path(path, "drive"), "autopilot"));
      constexpr double any_period{ 0.05 };// [s] the vehicle file does not state it
      if (setup.drive.has_autopilot and not control::are_usable(command_gate_limits(setup, any_period))) {
        throw ConfigError(member_path(member_path(path, "drive"), "command_gate")
                          + ": the limits of the command gate are not usable. They come from this section, from "
                            "cruise_speed and max_deceleration of speed_profile, and from turn_rate_max of the autopilot");
      }
      if (not control::are_usable(direct_gate_limits(setup, any_period))) {
        throw ConfigError(member_path(member_path(path, "drive"), "direct_gate")
                          + ": the limits of the direct gate are not usable. They come from this section, from steering "
                            "and longitudinal of the plant, from max_deceleration of speed_profile, and from "
                            "stopped_speed of guidance");
      }
    } else if (document.contains("sprung_body")) {
      throw ConfigError(member_path(path, "sprung_body") + ": only an ackermann vehicle can have one");
    }
    return setup;
  }

  void add_directory(Json& document, const std::filesystem::path& root, std::string_view directory)
  {
    const auto folder = root / directory;
    if (not std::filesystem::is_directory(folder)) { return; }
    std::vector<std::filesystem::path> files;
    for (const auto& entry : std::filesystem::directory_iterator{ folder }) {
      if (entry.is_regular_file() and entry.path().extension() == ".json") { files.push_back(entry.path()); }
    }
    std::ranges::sort(files);
    Json presets = Json::object();
    for (const auto& file : files) { presets[file.stem().string()] = config::load_document(file); }
    config::merge(document[std::string{ directory }], presets);
  }
}// namespace

auto shipped_config_root() -> std::filesystem::path { return CONTROLLER_CONFIG_ROOT; }

auto load_configuration_document(const ConfigSources& sources) -> Json
{
  const auto settings_path = sources.root / settings_file;
  Json document = std::filesystem::exists(settings_path) ? config::load_document(settings_path) : Json::object();
  require_object(document, settings_path.string());
  for (const auto directory : preset_directories) {
    if (not document.contains(directory)) { document[std::string{ directory }] = Json::object(); }
    add_directory(document, sources.root, directory);
  }
  for (const auto& overlay : sources.overlays) { config::merge(document, config::load_document(overlay)); }
  for (const auto& assignment : sources.assignments) { config::merge(document, config::assignment_patch(assignment)); }
  return document;
}

auto resolve_vehicle(const Json& document, const std::string& path) -> Vehicle
{
  require_object(document, path);
  refuse_other_keys(
    document,
    { "type", "label", "description", "plant", "actual_plant", "model", "mpc", "ground_estimator", "state_estimator", "speed_profile", "guidance", "local_map", "drive", "sprung_body" },
    path);
  if (not document.contains("type")) { throw ConfigError(member_path(path, "type") + ": missing (ackermann or skid_steer)"); }
  std::string type;
  config::read_onto(document.at("type"), type, member_path(path, "type"));

  Vehicle vehicle;
  read_member(document, "label", vehicle.label, path);
  if (type == "ackermann") {
    vehicle.setup = resolve_setup<AckermannVehicle>(document, path);
  } else if (type == "skid_steer") {
    vehicle.setup = resolve_setup<SkidSteerVehicle>(document, path);
  } else {
    throw ConfigError(member_path(path, "type") + ": expected ackermann or skid_steer, found " + type);
  }
  return vehicle;
}

namespace {
  // The presets in the member `key` of the document, each resolved under its name.
  template<typename Preset, typename Resolve>
  auto resolve_presets(const Json& document, std::string_view key, Resolve resolve) -> std::vector<Preset>
  {
    std::vector<Preset> presets;
    const auto found = document.find(key);
    if (found == document.end()) { return presets; }
    require_object(*found, std::string{ key });
    for (const auto& [name, preset] : found->items()) {
      presets.push_back(resolve(name, preset, member_path(key, name)));
    }
    return presets;
  }

  template<typename Presets> void require_preset(const Presets& presets, const std::string& name, std::string_view key)
  {
    if (std::ranges::find(presets, name, &std::ranges::range_value_t<Presets>::name) == presets.end()) {
      std::string known;
      for (const auto& preset : presets) { known += " " + preset.name; }
      throw ConfigError(std::string{ key } + ": no preset named " + name + "; known:" + known);
    }
  }

  template<typename Setup> auto setup_to_document(const Setup& setup) -> Json
  {
    Json document{ { "plant", config::to_json(setup.plant) },
      { "actual_plant", setup.actual_plant },
      { "model", config::to_json(setup.controller_model) },
      { "mpc", config::to_json(setup.mpc) },
      { "ground_estimator", config::to_json(setup.ground_estimator) },
      { "state_estimator", config::to_json(setup.state_estimator) },
      { "speed_profile", config::to_json(setup.speed_profile) },
      { "guidance", config::to_json(setup.guidance) },
      { "local_map", config::to_json(setup.local_map) },
      { "drive", config::to_json(setup.drive) } };
    if (setup.sprung_body) { document["sprung_body"] = config::to_json(*setup.sprung_body); }
    return document;
  }
}// namespace

auto settings_from_document(const Json& document) -> AppSettings
{
  require_object(document, "");
  refuse_other_keys(document,
    { "vehicle",
      "plant_model",
      "time_scale",
      "datum",
      "terrain",
      "terrain_scale",
      "terrain_aware_prediction",
      "surface",
      "surface_grip_scale",
      "map_surface",
      "headless",
      "costmap",
      "simulation",
      "vehicles",
      "terrains",
      "surfaces",
      "scenarios",
      "zone_set",
      "zone_sets",
      "sensor_set",
      "visualizer_sensor_set",
      "sensor_sets" },
    "");
  AppSettings settings;
  read_member(document, "vehicle", settings.vehicle, "");
  read_member(document, "plant_model", settings.plant_model, "");
  read_member(document, "time_scale", settings.time_scale, "");
  read_member(document, "datum", settings.datum, "");
  read_member(document, "terrain", settings.terrain, "");
  read_member(document, "terrain_scale", settings.terrain_scale, "");
  read_member(document, "terrain_aware_prediction", settings.terrain_aware_prediction, "");
  read_member(document, "surface", settings.surface, "");
  read_member(document, "surface_grip_scale", settings.surface_grip_scale, "");
  read_member(document, "map_surface", settings.map_surface, "");
  read_member(document, "zone_set", settings.zone_set, "");
  read_member(document, "sensor_set", settings.sensor_set, "");
  read_member(document, "visualizer_sensor_set", settings.visualizer_sensor_set, "");
  read_member(document, "headless", settings.headless, "");
  read_member(document, "costmap", settings.costmap, "");
  read_member(document, "simulation", settings.simulation, "");

  if (const auto vehicles = document.find("vehicles"); vehicles != document.end()) {
    require_object(*vehicles, "vehicles");
    for (const auto& [name, vehicle] : vehicles->items()) {
      settings.vehicles.emplace(name, resolve_vehicle(vehicle, member_path("vehicles", name)));
    }
  }
  settings.terrains = resolve_presets<TerrainPreset>(document, "terrains", resolve_terrain);
  settings.surfaces = resolve_presets<SurfacePreset>(document, "surfaces", resolve_surface);
  settings.scenarios = resolve_presets<Scenario>(document, "scenarios", resolve_scenario);
  settings.zone_sets = resolve_presets<ZoneSet>(document, "zone_sets", resolve_zone_set);
  settings.sensor_sets = resolve_presets<SensorSetPreset>(document, "sensor_sets", resolve_sensor_set);

  if (not settings.vehicles.contains(settings.vehicle)) {
    std::string known;
    for (const auto& [name, vehicle] : settings.vehicles) { known += " " + name; }
    throw ConfigError("vehicle: no vehicle named " + settings.vehicle + "; known:" + known);
  }
  require_preset(settings.terrains, settings.terrain, "terrain");
  require_preset(settings.surfaces, settings.surface, "surface");
  if (settings.map_surface) { require_preset(settings.surfaces, *settings.map_surface, "map_surface"); }
  if (settings.zone_set) { require_preset(settings.zone_sets, *settings.zone_set, "zone_set"); }
  require_preset(settings.sensor_sets, settings.sensor_set, "sensor_set");
  require_preset(settings.sensor_sets, settings.visualizer_sensor_set, "visualizer_sensor_set");
  return settings;
}

auto load_settings(const ConfigSources& sources) -> AppSettings
{
  return settings_from_document(load_configuration_document(sources));
}

auto settings_to_document(const AppSettings& settings) -> Json
{
  Json document{ { "vehicle", settings.vehicle },
    { "plant_model", config::to_json(settings.plant_model) },
    { "time_scale", settings.time_scale },
    { "datum", config::to_json(settings.datum) },
    { "terrain", settings.terrain },
    { "terrain_scale", settings.terrain_scale },
    { "terrain_aware_prediction", settings.terrain_aware_prediction },
    { "surface", settings.surface },
    { "surface_grip_scale", settings.surface_grip_scale },
    { "map_surface", config::to_json(settings.map_surface) },
    { "zone_set", config::to_json(settings.zone_set) },
    { "sensor_set", settings.sensor_set },
    { "visualizer_sensor_set", settings.visualizer_sensor_set },
    { "headless", config::to_json(settings.headless) },
    { "costmap", config::to_json(settings.costmap) },
    { "simulation", config::to_json(settings.simulation) } };
  Json& vehicles = document["vehicles"] = Json::object();
  for (const auto& [name, vehicle] : settings.vehicles) {
    Json entry = std::visit([](const auto& setup) { return setup_to_document(setup); }, vehicle.setup);
    entry["type"] = to_string(kind_of(vehicle));
    entry["label"] = vehicle.label;
    vehicles[name] = std::move(entry);
  }
  Json& terrains = document["terrains"] = Json::object();
  for (const auto& preset : settings.terrains) {
    terrains[preset.name] = config::to_json(preset.terrain);
    terrains[preset.name]["description"] = preset.description;
    terrains[preset.name]["confidence"] = preset.confidence;
  }
  Json& surfaces = document["surfaces"] = Json::object();
  for (const auto& preset : settings.surfaces) {
    surfaces[preset.name] = config::to_json(preset.surface);
    surfaces[preset.name]["description"] = preset.description;
    surfaces[preset.name]["confidence"] = preset.confidence;
  }
  Json& scenarios = document["scenarios"] = Json::object();
  for (const auto& scenario : settings.scenarios) {
    scenarios[scenario.name] = config::to_json(ScenarioDocument{ .description = scenario.description,
      .closed = scenario.closure == PathClosure::closed,
      .points = scenario.waypoints });
  }
  Json& zone_sets = document["zone_sets"] = Json::object();
  for (const auto& zone_set : settings.zone_sets) {
    zone_sets[zone_set.name] =
      config::to_json(ZoneSetDocument{ .description = zone_set.description, .zones = zone_set.zones });
  }
  Json& sensor_sets = document["sensor_sets"] = Json::object();
  for (const auto& preset : settings.sensor_sets) {
    sensor_sets[preset.name] = config::to_json(preset.sensors);
    sensor_sets[preset.name]["description"] = preset.description;
    sensor_sets[preset.name]["senses_ground"] = preset.senses_ground;
  }
  return document;
}

auto resolve_terrain(const std::string& name, const Json& document, const std::string& path) -> TerrainPreset
{
  require_object(document, path);
  TerrainPreset preset{ .name = name, .description = {}, .terrain = {}, .confidence = read_confidence(document, path) };
  read_member(document, "description", preset.description, path);
  config::read_onto(without_preset_members(document), preset.terrain, path);
  return preset;
}

auto resolve_surface(const std::string& name, const Json& document, const std::string& path) -> SurfacePreset
{
  require_object(document, path);
  SurfacePreset preset{ .name = name, .description = {}, .surface = {}, .confidence = read_confidence(document, path) };
  read_member(document, "description", preset.description, path);
  config::read_onto(without_preset_members(document), preset.surface, path);
  for (std::size_t i = 0; i < preset.surface.strips.size(); ++i) {
    const auto& strip = preset.surface.strips[i];
    const auto strip_path = config::element_path(member_path(path, "strips"), i);
    if (strip.width < 0.0) { throw ConfigError(member_path(strip_path, "width") + ": must not be negative"); }
    if (strip.edge < 0.0) { throw ConfigError(member_path(strip_path, "edge") + ": must not be negative"); }
  }
  return preset;
}

auto resolve_scenario(const std::string& name, const Json& document, const std::string& path) -> Scenario
{
  ScenarioDocument scenario;
  config::read_onto(document, scenario, path);
  if (scenario.points.size() < 2) { throw ConfigError(member_path(path, "points") + ": expected at least 2 waypoints"); }
  return Scenario{ .name = name,
    .description = scenario.description,
    .waypoints = scenario.points,
    .closure = scenario.closed ? PathClosure::closed : PathClosure::open };
}

auto resolve_sensor_set(const std::string& name, const Json& document, const std::string& path) -> SensorSetPreset
{
  require_object(document, path);
  SensorSetPreset preset{ .name = name, .description = {}, .sensors = {} };
  read_member(document, "description", preset.description, path);
  read_member(document, "senses_ground", preset.senses_ground, path);
  Json sensors = document;
  sensors.erase("description");
  sensors.erase("senses_ground");
  config::read_onto(sensors, preset.sensors, path);
  return preset;
}

auto resolve_zone_set(const std::string& name, const Json& document, const std::string& path) -> ZoneSet
{
  ZoneSetDocument zone_set;
  config::read_onto(document, zone_set, path);
  for (std::size_t index = 0; index < zone_set.zones.size(); ++index) {
    if (costmap::is_simple_polygon(zone_set.zones[index].boundary)) { continue; }
    throw ConfigError(member_path(config::element_path(member_path(path, "zones"), index), "boundary")
                      + ": expected at least 3 corners of a polygon whose edges do not cross");
  }
  return ZoneSet{ .name = name, .description = zone_set.description, .zones = zone_set.zones };
}

}// namespace app
