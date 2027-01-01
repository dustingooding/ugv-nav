#include "app/telemetry.hpp"

#include "app/surfaces.hpp"
#include "app/terrains.hpp"
#include "app/waypoint_input.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <iterator>
#include <numbers>
#include <optional>
#include <ranges>
#include <variant>
#include <vector>

#include "app/scenarios.hpp"

namespace app {

using planning::RouteMode;
using planning::ShapedLeg;

using control::GuidanceMode;
using control::MapFrame;
using control::ReferencePoint;
using control::SurfaceField;
using control::Terrain;
using control::track_width;
using control::TrackingMode;
using control::WaypointRecord;
using control::wheelbase;
using sim::SkidSteerPlant;

using nlohmann::json;

namespace {
  auto preset_to_json(const auto& preset) -> json
  {
    return { { "name", preset.name }, { "description", preset.description } };
  }

  auto named_presets_to_json(const auto& presets) -> json
  {
    std::vector<json> entries;
    std::ranges::transform(presets, std::back_inserter(entries), [](const auto& preset) { return preset_to_json(preset); });
    return entries;
  }

  auto vehicles_to_json(const AppSettings& settings) -> json
  {
    json vehicles = json::array();
    for (const auto& choice : vehicle_choices(settings)) {
      vehicles.push_back({ { "name", choice.name }, { "label", choice.label } });
    }
    return vehicles;
  }
}// namespace

auto knobs_to_json(const KnobRegistry& registry, const AppSettings& settings) -> json
{
  std::vector<json> knob_entries;
  std::ranges::transform(registry.knobs(active_kind(settings)), std::back_inserter(knob_entries), [&](const auto& knob) -> json {
    return { { "key", knob.key },
      { "group", knob.group },
      { "label", knob.label },
      { "unit", knob.unit },
      { "min", knob.min },
      { "max", knob.max },
      { "display_scale", knob.display_scale },
      { "logarithmic", knob.logarithmic },
      { "integer", knob.integer },
      { "value", knob.get(settings) } };
  });
  json knobs = knob_entries;
  // The knobs of a vehicle are the same for each of its drives.
  return { { "vehicle", settings.vehicle },
    { "vehicle_choice", vehicle_label(settings) },
    { "vehicles", vehicles_to_json(settings) },
    { "knobs", knobs },
    { "presets", named_presets_to_json(settings.scenarios) },
    { "terrain", settings.terrain },
    { "terrains", named_presets_to_json(settings.terrains) },
    { "surface", settings.surface },
    { "surfaces", named_presets_to_json(settings.surfaces) } };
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
        { "ok", record.within_tolerance },
        { "suggested", record.kind == control::WaypointKind::suggested } });
    }
    const auto achieved = std::ranges::count_if(records, [](const WaypointRecord& record) {
      return record.within_tolerance and record.kind == control::WaypointKind::required;
    });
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
  auto kind_name(control::WaypointKind kind) -> const char*
  {
    switch (kind) {
    case control::WaypointKind::suggested:
      return "suggested";
    case control::WaypointKind::searched:
      return "searched";
    case control::WaypointKind::required:
      break;
    }
    return "required";
  }

}// namespace

auto waypoints_to_json(const std::vector<control::Waypoint>& waypoints, const MapFrame& map_frame) -> json
{
  json points = json::array();
  json geodetic = json::array();
  json kinds = json::array();
  for (const auto& waypoint : waypoints) {
    points.push_back({ waypoint.x, waypoint.y });
    geodetic.push_back(geodetic_to_json(map_frame.to_geodetic(waypoint)));
    kinds.push_back(kind_name(waypoint.kind));
  }
  return { { "waypoints", points }, { "wgs84_waypoints", geodetic }, { "kinds", kinds } };
}


namespace {
  constexpr double radians_to_degrees = 180.0 / std::numbers::pi;

  // The path with its planned speed, sampled every few points, and its last point.
  auto path_to_json(const control::Course& course) -> json
  {
    const auto points = course.path().points();
    const auto& speeds = course.speeds();
    constexpr std::size_t stride = 5;
    auto sampled = std::views::zip(points, speeds)
                   | std::views::stride(stride)
                   | std::views::transform([](const auto& sample) -> json {
                       const auto& [point, speed] = sample;
                       return { point.x, point.y, speed };
                     });
    std::vector<json> path_points;
    std::ranges::copy(sampled, std::back_inserter(path_points));
    json path = path_points;
    path.push_back({ points.back().x, points.back().y, speeds.back() });
    return path;
  }

  auto gear_name(control::Gear gear) -> const char* { return gear == control::Gear::park ? "park" : "drive"; }

  auto emergency_stop_cause_name(const std::optional<control::EmergencyStopCause>& cause) -> json
  {
    if (not cause) { return nullptr; }
    switch (*cause) {
    case control::EmergencyStopCause::operator_command: return "operator";
    case control::EmergencyStopCause::solver_failures: return "solver";
    case control::EmergencyStopCause::state_lost: return "state";
    }
    return nullptr;
  }

  // The name of a kind of impasse in the messages.
  auto kind_name(control::ImpasseKind kind) -> const char*
  {
    constexpr std::array names{ "climb", "descent", "side_slope", "turn", "lethal_ground", "keep_out", "keep_in" };
    return names.at(static_cast<std::size_t>(kind));
  }

  // The kind of the zone that the vehicle breaks, or null.
  auto breach_to_json(const std::optional<costmap::ZoneKind>& breach) -> json
  {
    if (not breach) { return nullptr; }
    return *breach == costmap::ZoneKind::keep_out ? "keep_out" : "keep_in";
  }

  // The lethal ground or the zone that blocks the course or the heading, and where it is in the map frame.
  template<typename Simulation> auto blocked_to_json(const Simulation& simulation) -> json
  {
    const auto& blocked = simulation.guidance().status().blocked;
    const auto& mission = simulation.guidance().mission();
    if (not blocked) { return nullptr; }
    json result{ { "kind", kind_name(blocked->kind) }, { "distance", blocked->distance } };
    if (mission) {
      const auto place = simulation.guidance().place_on_route(blocked->distance);
      result.update({ { "x", place.x }, { "y", place.y } });
    } else {
      const auto& vehicle = vehicle_of(simulation).state();
      const double heading = simulation.guidance().heading_command().heading;
      result.update({ { "x", vehicle.x + blocked->distance * std::cos(heading) },
        { "y", vehicle.y + blocked->distance * std::sin(heading) } });
    }
    return result;
  }

  // How far the vehicle can go beside its route, how far beside it is, and the path that it follows there with its speed.
  template<typename Simulation> auto shift_to_json(const Simulation& simulation) -> json
  {
    const auto& guidance = simulation.guidance();
    const auto* beside = guidance.course_beside();
    return { { "offset", guidance.status().shift },
      { "corridor", guidance.mission() ? guidance.corridor_of(guidance.mission()->course()) : 0.0 },
      { "path", beside ? path_to_json(beside->course) : json(nullptr) } };
  }

  // Whether the vehicle stops or holds for `cause`.
  auto stops_for(const control::MotionState& motion, control::StopCause cause) -> bool
  {
    const auto* stopping = std::get_if<control::Stopping>(&motion);
    const auto* holding = std::get_if<control::Holding>(&motion);
    return (stopping and stopping->stop.cause == cause) or (holding and holding->cause == cause);
  }

  // The state of the guidance for the operator, and the waypoints passed on all routes (the last ones).
  template<typename Simulation> auto guidance_to_json(const Simulation& simulation) -> json
  {
    const auto& status = simulation.guidance().status();
    json log = json::array();
    constexpr std::size_t log_limit = 60;
    const auto& entries = status.waypoint_log;
    const auto first = entries.size() > log_limit ? entries.size() - log_limit : 0;
    for (auto i = first; i < entries.size(); ++i) {
      const auto& entry = entries[i];
      log.push_back({ { "route", entry.route },
        { "index", entry.index },
        { "lap", entry.record.lap },
        { "closest", entry.record.closest_approach },
        { "time", entry.record.time },
        { "ok", entry.record.within_tolerance },
        { "suggested", entry.record.kind == control::WaypointKind::suggested } });
    }
    return { { "gear", gear_name(status.gear) },
      { "emergency_stopped", status.emergency_stopped },
      { "emergency_stop_cause", emergency_stop_cause_name(status.emergency_stop_cause) },
      { "parked", status.parked },
      { "arrived", status.arrived },
      { "blocked", blocked_to_json(simulation) },
      { "held_short", status.held_short },
      { "shift", shift_to_json(simulation) },
      { "zone_breach", breach_to_json(status.zone_breach) },
      { "urgent_stop", status.urgent_stop },
      { "position_lost", stops_for(status.motion, control::StopCause::position_lost) },
      { "route", status.route },
      { "hold", simulation.reference().tracking == TrackingMode::hold },
      { "log", log } };
  }

  auto vehicle_details(const sim::AckermannPlantParams& params) -> json
  {
    return { { "kind", "ackermann" },
      { "wheelbase", wheelbase(params.axles) },
      { "turn_label", "Steering angle" },
      { "turn_unit", "deg" },
      { "turn_limit", params.steering.max_steering_angle * radians_to_degrees } };
  }

  auto vehicle_details(const SkidSteerPlant& plant) -> json
  {
    const auto& params = plant.params();
    return { { "kind", "skid_steer" },
      { "track_width", track_width(params.sides) },
      { "left_side", plant.left_side_speed() },
      { "right_side", plant.right_side_speed() },
      { "max_side_speed", params.limits.max_side_speed },
      { "turn_label", "Yaw rate" },
      { "turn_unit", "deg/s" },
      { "turn_limit", params.limits.max_yaw_rate * radians_to_degrees } };
  }

  template<typename Simulation>
  auto simulation_frame(const Simulation& simulation, const MapFrame& map_frame, bool paused, int course_version)
    -> json
  {
    const auto& state = vehicle_of(simulation).state();
    const auto& actuators = vehicle_of(simulation).actuators();
    const auto& output = simulation.last_output();
    const auto& check = output.diagnostics.check;
    const auto& reference = simulation.reference();
    const auto& longitudinal = vehicle_of(simulation).params().longitudinal;

    std::vector<json> predicted_points;
    std::ranges::transform(output.predicted_states, std::back_inserter(predicted_points), [](const auto& s) -> json {
      return { s.x, s.y };
    });
    json predicted = predicted_points;
    std::vector<json> reference_point_list;
    std::ranges::transform(reference.points, std::back_inserter(reference_point_list), [](const auto& point) -> json {
      return { point.x, point.y };
    });
    json reference_points = reference_point_list;
    const auto first_reference = reference.points.empty() ? ReferencePoint{} : reference.points.front();

    const auto& terrain = vehicle_of(simulation).terrain();
    const auto condition = vehicle_of(simulation).surface().at(state.x, state.y);
    json vehicle;
    if constexpr (std::is_same_v<std::remove_cvref_t<decltype(simulation)>, SkidSteerSimulation>) {
      vehicle = vehicle_details(vehicle_of(simulation));
    } else {
      vehicle = vehicle_details(vehicle_of(simulation).params());
    }
    vehicle.update({ { "x", state.x },
      { "elevation", terrain.height(state.x, state.y) },
      { "grade", 100.0 * terrain.slope_along(state.x, state.y, state.yaw) },
      { "net_acceleration", vehicle_of(simulation).net_acceleration() },
      { "grip", condition.grip },
      { "slip", vehicle_of(simulation).lateral_slip() },
      { "y", state.y },
      { "yaw", state.yaw },
      { "speed", state.speed },
      { "wgs84", geodetic_to_json(map_frame.to_geodetic({ .x = state.x, .y = state.y })) },
      { "turn", actuators.turn * radians_to_degrees },
      { "acceleration", actuators.acceleration },
      { "applied_drive", vehicle_of(simulation).applied_drive() },
      { "rolled_over", rolled_over(simulation) } });
    if constexpr (VehicleTypeOf<std::remove_cvref_t<decltype(simulation)>>::speed_driven) {
      vehicle["speed_setpoint"] = simulation.drive_command().speed;
    }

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
          { "track_position", reference.tracking == TrackingMode::position } } },
      { "heading_command",
        { { "heading", simulation.heading_command().heading }, { "speed", simulation.heading_command().speed } } },
      { "errors",
        { { "lateral", simulation.errors().lateral },
          { "heading", simulation.errors().heading },
          { "speed", simulation.errors().speed } } },
      { "solver",
        { { "status", to_string(output.diagnostics.status) },
          { "ok", is_usable(output.diagnostics) },
          { "check", check ? json(control::to_string(check->status)) : json(nullptr) },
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
      { "guidance", guidance_to_json(simulation) },
    };
  }

  template<typename Simulation>
  auto simulation_course(const Simulation& simulation, const MapFrame& map_frame, int course_version) -> json
  {
    json course = { { "version", course_version }, { "datum", geodetic_to_json(map_frame.origin()) } };
    if (not simulation.mission()) { return course; }

    const auto& active = simulation.mission()->course();
    course.update(waypoints_to_json(active.waypoints(), map_frame));
    course.update({ { "closed", active.path().is_closed() },
      { "length", active.path().length() },
      { "path", path_to_json(active) } });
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

namespace {
  auto route_cost_to_json(const std::optional<costmap::PathCost>& cost) -> json
  {
    if (not cost) { return nullptr; }
    return { { "mean", cost->mean }, { "highest", cost->highest } };
  }
}// namespace

namespace {
  // The operator's waypoints in the map frame, as sent.
  auto drawn_to_json(const std::vector<control::Waypoint>& waypoints) -> json
  {
    json points = json::array();
    for (const auto& waypoint : waypoints) { points.push_back({ waypoint.x, waypoint.y }); }
    return points;
  }

  // The legs that route search changed: their waypoints in the map frame and the length that search added.
  auto shaped_legs_to_json(const std::vector<ShapedLeg>& legs) -> json
  {
    json result = json::array();
    for (const auto& leg : legs) {
      result.push_back({ { "leg", leg.leg },
        { "from", { leg.from.x, leg.from.y } },
        { "to", { leg.to.x, leg.to.y } },
        { "added_length", leg.added_length } });
    }
    return result;
  }
}// namespace

auto preview_to_json(const RoutePreview& preview, const MapFrame& map_frame, double corridor) -> json
{
  const auto& course = preview.course;
  json verdict = { { "traversable", preview.traversable() }, { "ground_known", preview.ground_known } };
  if (preview.impasse) {
    const auto& impasse = *preview.impasse;
    const auto place = course.path().sample(impasse.distance);
    verdict["impasse"] = { { "kind", kind_name(impasse.kind) },
      { "distance", impasse.distance },
      { "x", place.x },
      { "y", place.y },
      { "grade", impasse.grade },
      { "miss", impasse.miss } };
  }
  json result = waypoints_to_json(course.waypoints(), map_frame);
  result.update({ { "pending", true },
    { "mode", preview.request.mode == RouteMode::append ? "append" : "replace" },
    { "closed", course.path().is_closed() },
    { "path", path_to_json(course) },
    { "verdict", verdict },
    { "length", preview.length },
    { "time", preview.time ? json(*preview.time) : json(nullptr) },
    { "cost", route_cost_to_json(preview.cost) },
    { "corridor", corridor },
    { "drawn", drawn_to_json(preview.request.waypoints) },
    { "leaves_zone", preview.leaves_zone },
    { "shaped", shaped_legs_to_json(preview.shaped_legs) } });
  return result;
}

auto terrain_to_json(const Terrain& terrain, const std::string& name, int version) -> json
{
  double x_min = -150.0, y_min = -150.0, x_max = 250.0, y_max = 200.0;
  json window = nullptr;// the area with sampled elevation
  if (const auto& samples = terrain.samples) {
    x_min = samples->origin_x;
    y_min = samples->origin_y;
    x_max = x_min + (samples->columns - 1) * samples->spacing;
    y_max = y_min + (samples->rows - 1) * samples->spacing;
    window = { x_min, y_min, x_max, y_max };
  }
  // A large area gets wider steps, so that a message has at most about this many heights.
  constexpr double most_heights = 100'000.0;
  const double spacing = std::max(2.5, std::sqrt((x_max - x_min) * (y_max - y_min) / most_heights));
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
    { "elevation_window", window },
    { "spacing", spacing },
    { "columns", columns },
    { "rows", rows },
    { "min", lowest },
    { "max", highest },
    { "heights", heights } };
}

auto surface_to_json(const SurfaceField& surface, const std::string& name, int version) -> json
{
  constexpr double x_min = -40.0, y_min = -40.0, x_max = 160.0, y_max = 90.0;
  constexpr double spacing = 1.0;// [m] narrow enough to show a stream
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

auto costmap_to_json(const costmap::Costmap& map, int version, const control::FrameTransform& frame) -> json
{
  const auto& grid = map.geometry();
  // A large map goes out with several cells in one, so that a message has at most this many values.
  constexpr double most_values = 1.0e6;
  const double cells_per_value = static_cast<double>(grid.cell_count()) / most_values;
  const int block = std::max(1, static_cast<int>(std::ceil(std::sqrt(cells_per_value))));
  return { { "version", version },
    { "frame", { frame.translation.x(), frame.translation.y(), frame.rotation } },
    { "origin_x", grid.origin_x },
    { "origin_y", grid.origin_y },
    { "resolution", grid.resolution * block },
    { "columns", (grid.columns + block - 1) / block },
    { "rows", (grid.rows + block - 1) / block },
    { "values", map.nav2_values(block) } };
}

auto MapWindowVersion::observe(const costmap::Costmap* map, const control::FrameTransform& frame) -> int
{
  std::optional<costmap::GridGeometry> geometry;
  std::vector<std::uint8_t> values;
  if (map != nullptr) {
    geometry = map->geometry();
    values = map->nav2_values();
  }
  if (geometry != geometry_ or values != values_ or frame != frame_) {
    geometry_ = geometry;
    frame_ = frame;
    values_ = std::move(values);
    ++version_;
  }
  return version_;
}

}// namespace app
