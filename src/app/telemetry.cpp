#include "app/telemetry.hpp"

#include "app/surfaces.hpp"
#include "app/terrains.hpp"
#include "app/waypoint_input.hpp"

#include <algorithm>
#include <cstddef>
#include <numbers>
#include <variant>

#include "app/scenarios.hpp"

namespace control::app {

using nlohmann::json;

namespace {
  auto terrains_to_json() -> json
  {
    json terrains = json::array();
    for (const auto& preset : terrain_presets()) {
      terrains.push_back({ { "name", preset.name }, { "description", preset.description } });
    }
    return terrains;
  }

  auto surfaces_to_json() -> json
  {
    json surfaces = json::array();
    for (const auto& preset : surface_presets()) {
      surfaces.push_back({ { "name", preset.name }, { "description", preset.description } });
    }
    return surfaces;
  }
}// namespace

auto knobs_to_json(const KnobRegistry& registry, const AppSettings& settings) -> json
{
  json knobs = json::array();
  for (const auto& knob : registry.knobs(settings.vehicle)) {
    knobs.push_back({ { "key", knob.key },
      { "group", knob.group },
      { "label", knob.label },
      { "unit", knob.unit },
      { "min", knob.min },
      { "max", knob.max },
      { "display_scale", knob.display_scale },
      { "logarithmic", knob.logarithmic },
      { "integer", knob.integer },
      { "value", knob.get(settings) } });
  }
  json presets = json::array();
  for (const auto& scenario : scenarios()) {
    presets.push_back({ { "name", scenario.name }, { "description", scenario.description } });
  }
  return { { "vehicle", to_string(settings.vehicle) },
    { "vehicles",
      json::array({ { { "kind", "ackermann" }, { "label", "Ackermann (car-like)" } },
        { { "kind", "skid_steer" }, { "label", "Skid-steer (tracked / differential)" } } }) },
    { "knobs", knobs },
    { "presets", presets },
    { "terrain", settings.terrain },
    { "terrains", terrains_to_json() },
    { "surface", settings.surface },
    { "surfaces", surfaces_to_json() } };
}

namespace {
  template<typename Simulation> auto mission_to_json(const Simulation& simulation, int course_version) -> json
  {
    json mission = { { "course_version", course_version } };
    const auto& optional_mission = simulation.mission();
    if (not optional_mission) { return mission; }

    const auto& active = *optional_mission;
    json history = json::array();
    const auto& records = active.history();
    constexpr std::size_t history_limit = 40;
    const auto first = records.size() > history_limit ? records.size() - history_limit : 0;
    for (auto i = first; i < records.size(); ++i) {
      const auto& record = records[i];
      history.push_back({ { "index", record.index },
        { "lap", record.lap },
        { "closest", record.closest_approach },
        { "time", record.time },
        { "ok", record.within_tolerance } });
    }
    const auto achieved = std::ranges::count_if(records, &WaypointRecord::within_tolerance);
    mission.update({ { "next", active.next_waypoint() },
      { "laps", active.laps() },
      { "completed", active.completed() },
      { "progress", active.progress() },
      { "tolerance", active.tolerance() },
      { "achieved", achieved },
      { "passed", records.size() },
      { "history", history } });
    return mission;
  }
}// namespace

namespace {
  constexpr double radians_to_degrees = 180.0 / std::numbers::pi;

  auto vehicle_details(const AckermannPlant& plant) -> json
  {
    const auto& geometry = plant.params().geometry;
    return { { "kind", "ackermann" },
      { "wheelbase", geometry.wheelbase },
      { "turn_label", "Steering angle" },
      { "turn_unit", "deg" },
      { "turn_limit", geometry.max_steering_angle * radians_to_degrees } };
  }

  auto vehicle_details(const SkidSteerPlant& plant) -> json
  {
    const auto& geometry = plant.params().geometry;
    return { { "kind", "skid_steer" },
      { "track_width", geometry.track_width },
      { "left_track", plant.left_track_speed() },
      { "right_track", plant.right_track_speed() },
      { "max_track_speed", geometry.max_track_speed },
      { "turn_label", "Yaw rate" },
      { "turn_unit", "deg/s" },
      { "turn_limit", geometry.max_yaw_rate * radians_to_degrees } };
  }

  template<typename Simulation>
  auto simulation_frame(const Simulation& simulation, const MapFrame& map_frame, bool paused, int course_version)
    -> json
  {
    const auto& state = simulation.plant().state();
    const auto& actuators = simulation.plant().actuators();
    const auto& output = simulation.last_output();
    const auto& reference = simulation.reference();
    const auto& longitudinal = simulation.plant().params().longitudinal;

    json predicted = json::array();
    for (const auto& predicted_state : output.predicted_states) {
      predicted.push_back({ predicted_state.x, predicted_state.y });
    }
    json reference_points = json::array();
    for (const auto& point : reference.points) { reference_points.push_back({ point.x, point.y }); }
    const auto first_reference = reference.points.empty() ? ReferencePoint{} : reference.points.front();

    const auto& terrain = simulation.plant().terrain();
    const auto condition = simulation.plant().surface().at(state.x, state.y);
    auto vehicle = vehicle_details(simulation.plant());
    vehicle.update({ { "x", state.x },
      { "elevation", terrain.height(state.x, state.y) },
      { "grade", 100.0 * terrain.slope_along(state.x, state.y, state.yaw) },
      { "net_acceleration", simulation.plant().net_acceleration() },
      { "grip", condition.grip },
      { "slip", simulation.plant().lateral_slip() },
      { "y", state.y },
      { "yaw", state.yaw },
      { "speed", state.speed },
      { "wgs84", geodetic_to_json(map_frame.to_geodetic({ .x = state.x, .y = state.y })) },
      { "turn", actuators.turn * radians_to_degrees },
      { "acceleration", actuators.acceleration } });

    return {
      { "t", simulation.time() },
      { "paused", paused },
      { "mode", simulation.mode() == GuidanceMode::waypoints ? "waypoints" : "heading_speed" },
      { "vehicle", vehicle },
      { "command",
        { { "acceleration", simulation.command().acceleration },
          { "turn", simulation.command().turn * radians_to_degrees } } },
      { "target",
        { { "yaw", first_reference.yaw },
          { "speed", first_reference.speed },
          { "track_position", reference.track_position } } },
      { "heading_command",
        { { "heading", simulation.heading_command().heading }, { "speed", simulation.heading_command().speed } } },
      { "errors",
        { { "lateral", simulation.errors().lateral },
          { "heading", simulation.errors().heading },
          { "speed", simulation.errors().speed } } },
      { "solver",
        { { "status", to_string(output.diagnostics.status) },
          { "ok", is_usable(output.diagnostics.status) },
          { "iterations", output.diagnostics.iterations },
          { "assembly_ms", output.diagnostics.assembly_time_ms },
          { "solve_ms", output.diagnostics.solve_time_ms },
          { "compute_ms", output.diagnostics.compute_time_ms() },
          { "objective", output.diagnostics.objective } } },
      { "limits",
        { { "acceleration", longitudinal.max_acceleration }, { "deceleration", longitudinal.max_deceleration } } },
      { "predicted", predicted },
      { "reference", reference_points },
      { "mission", mission_to_json(simulation, course_version) },
    };
  }

  template<typename Simulation>
  auto simulation_course(const Simulation& simulation, const MapFrame& map_frame, int course_version) -> json
  {
    json course = { { "version", course_version }, { "datum", geodetic_to_json(map_frame.origin()) } };
    if (not simulation.mission()) { return course; }

    const auto& active = simulation.mission()->course();
    json waypoints = json::array();
    json geodetic_waypoints = json::array();
    for (const auto& waypoint : active.waypoints()) {
      waypoints.push_back({ waypoint.x, waypoint.y });
      geodetic_waypoints.push_back(geodetic_to_json(map_frame.to_geodetic(waypoint)));
    }

    json path = json::array();
    const auto points = active.path().points();
    const auto& speeds = active.speeds();
    constexpr std::size_t stride = 5;
    for (std::size_t i = 0; i < points.size(); i += stride) { path.push_back({ points[i].x, points[i].y, speeds[i] }); }
    path.push_back({ points.back().x, points.back().y, speeds.back() });

    course.update({ { "closed", active.path().is_closed() },
      { "length", active.path().length() },
      { "waypoints", waypoints },
      { "wgs84_waypoints", geodetic_waypoints },
      { "path", path } });
    return course;
  }
}// namespace

auto frame_to_json(const AnySimulation& simulation, const MapFrame& map_frame, bool paused, int course_version) -> json
{
  return std::visit(
    [&](const auto& active) { return simulation_frame(active, map_frame, paused, course_version); }, simulation);
}

auto course_to_json(const AnySimulation& simulation, const MapFrame& map_frame, int course_version) -> json
{
  return std::visit(
    [&](const auto& active) { return simulation_course(active, map_frame, course_version); }, simulation);
}

auto terrain_to_json(const Terrain& terrain, const std::string& name, int version) -> json
{
  constexpr double x_min = -150.0, y_min = -150.0, x_max = 250.0, y_max = 200.0, spacing = 2.5;
  const auto columns = static_cast<int>((x_max - x_min) / spacing) + 1;
  const auto rows = static_cast<int>((y_max - y_min) / spacing) + 1;
  json heights = json::array();
  double lowest = terrain.height(x_min, y_min), highest = lowest;
  for (int row = 0; row < rows; ++row) {
    for (int column = 0; column < columns; ++column) {
      const double height = terrain.height(x_min + column * spacing, y_min + row * spacing);
      lowest = std::min(lowest, height);
      highest = std::max(highest, height);
      heights.push_back(std::round(height * 100.0) / 100.0);
    }
  }
  return { { "version", version },
    { "name", name },
    { "bounds", { x_min, y_min, x_max, y_max } },
    { "spacing", spacing },
    { "columns", columns },
    { "rows", rows },
    { "min", lowest },
    { "max", highest },
    { "heights", heights } };
}

auto surface_to_json(const SurfaceField& surface, const std::string& name, int version) -> json
{
  constexpr double x_min = -40.0, y_min = -40.0, x_max = 160.0, y_max = 90.0, spacing = 2.5;
  const auto columns = static_cast<int>((x_max - x_min) / spacing) + 1;
  const auto rows = static_cast<int>((y_max - y_min) / spacing) + 1;
  json grip = json::array();
  json drag = json::array();
  double lowest = 1.0, highest = 1.0, max_drag = 1.0;
  for (int row = 0; row < rows; ++row) {
    for (int column = 0; column < columns; ++column) {
      const auto condition = surface.at(x_min + column * spacing, y_min + row * spacing);
      lowest = std::min(lowest, condition.grip);
      highest = std::max(highest, condition.grip);
      max_drag = std::max(max_drag, condition.drag);
      grip.push_back(std::round(condition.grip * 1000.0) / 1000.0);
      drag.push_back(std::round(condition.drag * 1000.0) / 1000.0);
    }
  }
  return { { "version", version },
    { "name", name },
    { "bounds", { x_min, y_min, x_max, y_max } },
    { "spacing", spacing },
    { "columns", columns },
    { "rows", rows },
    { "min", lowest },
    { "max", highest },
    { "max_drag", max_drag },
    { "grip", grip },
    { "drag", drag } };
}

}// namespace control::app
