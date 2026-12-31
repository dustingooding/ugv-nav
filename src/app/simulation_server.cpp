#include "app/simulation_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>

#include "app/configuration.hpp"
#include "app/elevation_input.hpp"
#include "app/sensor_switches.hpp"
#include "app/surfaces.hpp"
#include "app/telemetry.hpp"
#include "app/zone_input.hpp"
#include "app/terrains.hpp"

namespace app {

using planning::PlannerMap;
using planning::RouteRequest;
using planning::Taken;

using control::GuidanceMode;
using control::HeadingSpeedCommand;
using control::is_closed;
using control::MapFrame;
using control::path_closure;
using control::PathClosure;
using control::VehicleState;
using control::Waypoint;

using nlohmann::json;
using namespace std::chrono_literals;

namespace {
  constexpr auto frame_interval = 33ms;
  constexpr auto loop_sleep = 2ms;
  constexpr double max_real_step = 0.1;
  constexpr double degrees_to_radians = std::numbers::pi / 180.0;

  void respond_json(httplib::Response& response, const json& body)
  {
    response.set_content(body.dump(), "application/json");
  }

  void respond_error(httplib::Response& response, int status, const std::string& message)
  {
    response.status = status;
    respond_json(response, { { "error", message } });
  }

  // Wraps a handler so that malformed input gives a 400 response. The connection stays open.
  template<typename Handler> auto json_endpoint(Handler handler)
  {
    return [handler](const httplib::Request& request, httplib::Response& response) {
      try {
        handler(json::parse(request.body.empty() ? "{}" : request.body), response);
      } catch (const std::exception& error) {
        respond_error(response, 400, error.what());
      }
    };
  }

  // The current command to the vehicle. It stays the same when the vehicle type changes.
  struct Guidance
  {
    GuidanceMode mode;
    HeadingSpeedCommand heading;
    std::vector<Waypoint> waypoints;
    PathClosure closure;
    std::optional<double> most_offset;
  };
}// namespace

SimulationServer::SimulationServer(AppSettings settings, std::filesystem::path web_root)
  : settings_{ std::move(settings) }, web_root_{ std::move(web_root) }, simulation_{ make_simulation(settings_, {}) },
    map_frame_{ settings_.datum }
{
  planner_.set_world(planner_world(settings_));
  unlearned_.clear();
  if (const auto initial = find_scenario(settings_.scenarios, "circuit")) { load_scenario(*initial); }
  set_gear(control::Gear::park);
  register_routes();
}

SimulationServer::~SimulationServer()
{
  {
    const std::scoped_lock lock{ frame_mutex_ };
    stopping_ = true;
  }
  frame_ready_.notify_all();
  http_.stop();
}

auto SimulationServer::run(const std::string& host, int port) -> bool
{
  simulation_thread_ = std::jthread{ [this](const std::stop_token& stop) { simulation_loop(stop); } };
  std::cout << "ugv-nav visualizer: http://" << host << ':' << port << "/\n" << std::flush;
  return http_.listen(host, port);
}

void SimulationServer::simulation_loop(const std::stop_token& stop)
{
  using clock = std::chrono::steady_clock;
  auto previous = clock::now();
  auto last_frame = previous;
  double pending_time = 0.0;

  while (not stop.stop_requested()) {
    std::this_thread::sleep_for(loop_sleep);
    const auto now = clock::now();
    const double real_step = std::min(std::chrono::duration<double>(now - previous).count(), max_real_step);
    previous = now;

    {
      const std::scoped_lock lock{ simulation_mutex_ };
      if (not paused_) {
        pending_time += real_step * settings_.time_scale;
        std::visit(
          [&](auto& simulation) {
            const double dt = simulation.physics_dt();
            // A vehicle that rolled over lies there until a reset.
            while (pending_time >= dt and not rolled_over(simulation)) {
              simulation.step();
              pending_time -= dt;
            }
            if (rolled_over(simulation)) { pending_time = 0.0; }
          },
          simulation_);
      } else {
        pending_time = 0.0;
      }
      exchange_with_planner();
    }

    if (now - last_frame >= frame_interval) {
      last_frame = now;
      publish_frame();
    }
  }
}

void SimulationServer::publish_frame()
{
  std::string frame;
  {
    const std::scoped_lock lock{ simulation_mutex_ };
    auto data = frame_to_json(simulation_, map_frame_, paused_, course_version_);
    data["terrain_version"] = terrain_version_;
    data["zones_version"] = zones_version_;
    data["costmap_version"] = planner_.map_version();
    data["local_costmap_version"] = local_costmap_version_.observe(local_costmap(), local_costmap_frame());
    data["sensor_set"] = settings_.sensor_set;
    data["sensors"] = sensors_to_json(simulation_);
    data["estimate"] = estimate_to_json(simulation_);
    data["pending"] = supervisor_.gate().pending().has_value();
    data["pending_version"] = pending_version_;
    data["planning"] = supervisor_.planning();
    data["planner_error"] = planner_error_;
    data["auto_approve"] = supervisor_.gate().auto_approve();
    frame = data.dump();
  }
  {
    const std::scoped_lock lock{ frame_mutex_ };
    frame_ = std::move(frame);
    ++frame_id_;
  }
  frame_ready_.notify_all();
}

void SimulationServer::apply_settings()
{
  ++terrain_version_;
  std::visit([&](auto& simulation) { app::apply_settings(simulation, settings_); }, simulation_);
  planner_.set_world(planner_world(settings_));
  unlearned_.clear();
  ++course_version_;
}

// Gives the simulation and the planner the elevation of more ground around the same place.
void SimulationServer::extend_elevation()
{
  ++terrain_version_;
  std::visit([&](auto& simulation) { apply_elevation(simulation, settings_); }, simulation_);
  planner_.change_elevation(planner_world(settings_));
}

// Gives the zones to the guidance at once, and to the planner, which plans the pending route again.
void SimulationServer::change_zones(std::vector<costmap::Zone> zones)
{
  declare_zones(settings_, std::move(zones));
  ++zones_version_;
  std::visit([&](auto& simulation) { install_zones(simulation, settings_); }, simulation_);
  planner_.change_zones(planner_world(settings_));
  auto request = std::visit([&](const auto& simulation) { return supervisor_.zones_changed(simulation); }, simulation_);
  if (request) { planner_.submit(std::move(*request)); }
  ++pending_version_;
}

// Drops the route that waits for approval and the requests that the planner works on.
void SimulationServer::drop_plans()
{
  supervisor_.clear_pending();
  planner_.cancel();
  planner_error_.clear();
  ++pending_version_;
}

auto SimulationServer::vehicle_pose() const -> VehicleState
{
  return std::visit([](const auto& simulation) { return vehicle_of(simulation).state(); }, simulation_);
}

void SimulationServer::load_scenario(const Scenario& scenario)
{
  drop_plans();
  start_pose_ = start_pose(scenario);
  std::visit(
    [&](auto& simulation) {
      simulation.reset(start_pose_);
      simulation.follow_waypoints(scenario.waypoints, scenario.closure);
    },
    simulation_);
  ++course_version_;
}

// Builds the simulation again for another vehicle or drive at the current pose, and keeps the active guidance.
void SimulationServer::switch_vehicle(const std::string& choice)
{
  if (choice == vehicle_label(settings_)) { return; }
  auto settings = settings_;
  if (not choose_vehicle(settings, choice)) { throw std::invalid_argument("unknown vehicle: " + choice); }
  drop_plans();
  const auto gear_before = gear();
  const bool stopped_before = emergency_stopped();
  auto pose = vehicle_pose();
  pose.speed = 0.0;
  auto guidance = std::visit(
    [](const auto& simulation) {
      const auto& mission = simulation.mission();
      return Guidance{ .mode = simulation.mode(),
        .heading = simulation.heading_command(),
        .waypoints = mission ? mission->course().waypoints() : std::vector<Waypoint>{},
        .closure = path_closure(mission and mission->course().path().is_closed()),
        .most_offset = mission ? mission->course().most_offset() : std::nullopt };
    },
    simulation_);

  settings_ = std::move(settings);
  planner_.set_world(planner_world(settings_));
  unlearned_.clear();
  simulation_ = make_simulation(settings_, pose);
  std::visit(
    [&](auto& simulation) {
      if (guidance.mode == GuidanceMode::waypoints and guidance.waypoints.size() >= 2) {
        control::Course course{ guidance.waypoints, guidance.closure, simulation.speed_profile() };
        course.set_most_offset(guidance.most_offset);
        simulation.follow_course(std::move(course));
      } else if (guidance.mode == GuidanceMode::heading_speed) {
        guidance.heading.speed = std::min(guidance.heading.speed,
          setup_for<std::decay_t<decltype(simulation)>>(settings_).plant.longitudinal.max_speed);
        simulation.command_heading_speed(guidance.heading);
      } else {
        simulation.clear_command();
      }
    },
    simulation_);
  set_gear(gear_before);
  if (stopped_before) { emergency_stop(); }
  ++course_version_;
}

// Moves the vehicle and the map to another place (see teleport). The plans of the old place are dropped.
void SimulationServer::go_to(const TeleportRequest& request)
{
  drop_plans();
  supervisor_ = RouteSupervisor{ supervisor_.gate().auto_approve() };
  teleport(simulation_, settings_, request);
  map_frame_ = MapFrame{ settings_.datum };
  start_pose_ = {};
  planner_.move_to(planner_world(settings_));
  unlearned_.clear();
  ++terrain_version_;
  ++zones_version_;
  ++course_version_;
}

void SimulationServer::set_gear(control::Gear gear)
{
  std::visit([&](auto& simulation) { simulation.set_gear(gear); }, simulation_);
}

auto SimulationServer::gear() const -> control::Gear
{
  return std::visit([](const auto& simulation) { return simulation.guidance().status().gear; }, simulation_);
}

void SimulationServer::emergency_stop()
{
  std::visit([](auto& simulation) { simulation.emergency_stop(); }, simulation_);
}

auto SimulationServer::emergency_stopped() const -> bool
{
  return std::visit([](const auto& simulation) { return simulation.guidance().status().emergency_stopped; }, simulation_);
}

// The guidance's local map, or null without one. Call it under the simulation lock.
auto SimulationServer::local_costmap_frame() const -> control::FrameTransform
{
  return std::visit([](const auto& simulation) { return simulation.guidance().odom_to_map(); }, simulation_);
}

auto SimulationServer::local_costmap() const -> const costmap::Costmap*
{
  return std::visit([](const auto& simulation) { return simulation.guidance().local_costmap(); }, simulation_);
}

// Tells the planner once a second where the vehicle is and what it measured of the ground, as a vehicle does over a
// link.
void SimulationServer::report_to_planner()
{
  auto readings = std::visit([](auto& simulation) { return simulation.take_ground_readings(); }, simulation_);
  unlearned_.insert(unlearned_.end(), readings.begin(), readings.end());
  const auto now = std::chrono::steady_clock::now();
  if (now - last_report_ < std::chrono::seconds{ 1 }) { return; }
  last_report_ = now;
  planner_.add_readings(std::exchange(unlearned_, {}));
  const auto vehicle = std::visit([](const auto& simulation) { return simulation.measured_state(); }, simulation_);
  planner_.follow({ .x = vehicle.x, .y = vehicle.y });
}

// Takes the planner's answers when there are any, and asks it for a verdict on each impasse report and for a way around
// what blocks or holds the vehicle.
void SimulationServer::exchange_with_planner()
{
  report_to_planner();
  if (auto ground = planner_.take_ground()) {
    std::visit([&](auto& simulation) { simulation.set_ground_snapshot(std::move(ground)); }, simulation_);
  }
  if (auto verdict = planner_.take_verdict()) { supervisor_.take_verdict(std::move(*verdict)); }
  if (auto request =
        std::visit([&](const auto& simulation) { return supervisor_.verdict_request(simulation); }, simulation_)) {
    planner_.submit(std::move(*request));
  }
  const bool pending_before = supervisor_.gate().pending().has_value();
  if (auto result = planner_.take()) {
    planner_error_ = result->error;
    const auto taken =
      std::visit([&](auto& simulation) { return supervisor_.take(simulation, std::move(*result)); }, simulation_);
    ++pending_version_;
    if (taken == Taken::applied) { after_route_applied(); }
  }
  if (std::visit([&](auto& simulation) { return supervisor_.advance(simulation); }, simulation_)) {
    after_route_applied();
  }
  auto request = std::visit([&](const auto& simulation) { return supervisor_.replan_request(simulation); }, simulation_);
  if (request) { planner_.submit(std::move(*request)); }
  if (supervisor_.gate().pending().has_value() != pending_before) { ++pending_version_; }
}

// The vehicle starts again at the start of its course on a reset.
void SimulationServer::after_route_applied()
{
  start_pose_ = std::visit(
    [](const auto& simulation) {
      const auto start = simulation.mission()->course().path().sample(0.0);
      return VehicleState{ .x = start.x, .y = start.y, .yaw = start.yaw, .speed = 0.0 };
    },
    simulation_);
  ++course_version_;
}

// Asks the planner for the route. Its answer goes through the approval gate (see exchange_with_planner).
void SimulationServer::send_route(const WaypointRequest& request, RouteMode mode)
{
  const RouteRequest route{
    .waypoints = resolve_waypoints(request, map_frame_),
    .closure = request.closure,
    .mode = mode,
    .most_offset = request.most_offset
  };
  planner_error_.clear();
  planner_.submit(
    std::visit([&](const auto& simulation) { return supervisor_.request(simulation, route); }, simulation_));
}

void SimulationServer::perform_action(const std::string& action)
{
  if (action == "reset") {
    std::visit([&](auto& simulation) { simulation.reset(start_pose_); }, simulation_);
  } else if (action == "pause") {
    paused_ = true;
  } else if (action == "resume") {
    paused_ = false;
  } else if (action == "toggle_pause") {
    paused_ = not paused_;
  } else if (action == "step") {
    paused_ = true;
    std::visit([](auto& simulation) { simulation.step(); }, simulation_);
  } else if (action == "disturb") {
    std::visit([](auto& simulation) { simulation.disturb(1.5, 0.25); }, simulation_);
  } else {
    throw std::invalid_argument("unknown action: " + action);
  }
}

auto SimulationServer::knobs_response() const -> json { return knobs_to_json(knobs_, settings_); }

void SimulationServer::register_routes()
{
  if (not http_.set_mount_point("/", web_root_.string())) {
    std::cerr << "warning: web root not found: " << web_root_ << '\n';
  }

  http_.Get("/api/knobs", [this](const httplib::Request&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    respond_json(response, knobs_response());
  });

  // The configuration of the session with the knob edits, every value stated: save it as a vehicle file or an overlay.
  http_.Get("/api/config", [this](const httplib::Request&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    respond_json(response, settings_to_document(settings_));
  });

  http_.Post("/api/knobs", json_endpoint([this](const json& body, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    for (const auto& [key, value] : body.items()) {
      if (not knobs_.apply(settings_, key, value.get<double>())) {
        throw std::invalid_argument("unknown knob: " + key);
      }
    }
    apply_settings();
    respond_json(response, knobs_response());
  }));

  http_.Post("/api/heading", json_endpoint([this](const json& body, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    const bool was_following =
      std::visit([](const auto& simulation) { return simulation.mode() == GuidanceMode::waypoints; }, simulation_);
    const HeadingSpeedCommand command{ .heading = body.at("heading_deg").get<double>() * degrees_to_radians,
      .speed = body.at("speed").get<double>() };
    std::visit([&](auto& simulation) { simulation.command_heading_speed(command); }, simulation_);
    if (was_following) { ++course_version_; }
    respond_json(response, { { "ok", true } });
  }));

  // A route: "mode" is "replace" (the default) or "append". It waits for approval unless auto-approve is on.
  http_.Post("/api/waypoints", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto request = parse_waypoint_request(body);
    if (not request) { return respond_error(response, 400, request.error()); }
    const auto mode_name = body.value("mode", std::string{ "replace" });
    if (mode_name != "replace" and mode_name != "append") {
      return respond_error(response, 400, "mode must be 'replace' or 'append'");
    }
    const std::scoped_lock lock{ simulation_mutex_ };
    send_route(*request, mode_name == "append" ? RouteMode::append : RouteMode::replace);
    respond_json(response,
      { { "ok", true },
        { "datum", geodetic_to_json(map_frame_.origin()) },
        { "planning", supervisor_.planning() } });
  }));

  http_.Post("/api/gear", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto name = body.at("gear").get<std::string>();
    if (name != "park" and name != "drive") { return respond_error(response, 400, "gear must be 'park' or 'drive'"); }
    const std::scoped_lock lock{ simulation_mutex_ };
    try {
      set_gear(name == "park" ? control::Gear::park : control::Gear::drive);
    } catch (const std::logic_error& refused) {
      return respond_error(response, 409, refused.what());
    }
    respond_json(response, { { "gear", name } });
  }));

  // Stops the vehicle as an urgent stop brakes and latches it in Park (see GuidanceRunner::emergency_stop).
  http_.Post("/api/estop", json_endpoint([this](const json&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    emergency_stop();
    respond_json(response, { { "emergency_stopped", true } });
  }));

  // Ends the emergency stop. The vehicle stays in Park.
  http_.Post("/api/estop/release", json_endpoint([this](const json&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    std::visit([](auto& simulation) { simulation.release_emergency_stop(); }, simulation_);
    respond_json(response, { { "emergency_stopped", false } });
  }));

  http_.Get("/api/pending", [this](const httplib::Request&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    const auto& pending = supervisor_.gate().pending();
    if (not pending) { return respond_json(response, { { "pending", false } }); }
    const double corridor = std::visit(
      [&](const auto& simulation) { return simulation.guidance().corridor_of(pending->course); }, simulation_);
    respond_json(response, preview_to_json(*pending, map_frame_, corridor));
  });

  http_.Post("/api/approve", json_endpoint([this](const json&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    const auto route_of = [](const auto& simulation) { return simulation.guidance().status().route; };
    const int route_before = std::visit(route_of, simulation_);
    const bool released = std::visit([&](auto& simulation) { return supervisor_.approve(simulation); }, simulation_);
    if (not released) { return respond_error(response, 409, "no route waits for approval"); }
    ++pending_version_;
    if (std::visit(route_of, simulation_) != route_before) { after_route_applied(); }
    respond_json(response, { { "ok", true } });
  }));

  // Drops the route that waits, and gives it back for editing.
  http_.Post("/api/reject", json_endpoint([this](const json&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    const auto rejected = supervisor_.reject();
    if (not rejected) { return respond_error(response, 409, "no route waits for approval"); }
    ++pending_version_;
    json result = waypoints_to_json(rejected->waypoints, map_frame_);
    result.update({ { "closed", is_closed(rejected->closure) },
      { "most_offset", rejected->most_offset ? json(*rejected->most_offset) : json(nullptr) },
      { "mode", rejected->mode == RouteMode::append ? "append" : "replace" } });
    respond_json(response, result);
  }));

  // Drops the route and the route that waits. The vehicle holds until the next one. Refused while the vehicle moves.
  http_.Post("/api/clear", json_endpoint([this](const json&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    try {
      std::visit([](auto& simulation) { simulation.clear_command(); }, simulation_);
    } catch (const std::logic_error& refused) {
      return respond_error(response, 409, refused.what());
    }
    drop_plans();
    ++course_version_;
    respond_json(response, { { "ok", true } });
  }));

  http_.Post("/api/auto_approve", json_endpoint([this](const json& body, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    supervisor_.set_auto_approve(body.at("auto_approve").get<bool>());
    respond_json(response, { { "auto_approve", supervisor_.gate().auto_approve() } });
  }));

  // Moves the datum. The course and vehicle keep their positions in the map frame.
  http_.Post("/api/datum", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto datum = parse_geodetic_position(body.at("datum"));
    if (not datum) { return respond_error(response, 400, datum.error()); }
    const std::scoped_lock lock{ simulation_mutex_ };
    map_frame_ = MapFrame{ *datum };
    ++course_version_;
    respond_json(response, { { "datum", geodetic_to_json(map_frame_.origin()) } });
  }));

  // Puts the vehicle at rest at another place: { "position": [lat, lon], "elevation": {grid} } (see teleport).
  http_.Post("/api/teleport", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto request = parse_teleport_request(body);
    if (not request) { return respond_error(response, 400, request.error()); }
    const std::scoped_lock lock{ simulation_mutex_ };
    go_to(*request);
    respond_json(response, { { "datum", geodetic_to_json(map_frame_.origin()) } });
  }));

  http_.Post("/api/vehicle", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto choice = body.at("name").get<std::string>();
    const std::scoped_lock lock{ simulation_mutex_ };
    switch_vehicle(choice);
    respond_json(response, knobs_response());
  }));

  http_.Post("/api/terrain", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto name = body.at("name").get<std::string>();
    if (not find_terrain(settings_.terrains, name)) { throw std::invalid_argument("unknown terrain: " + name); }
    const std::scoped_lock lock{ simulation_mutex_ };
    settings_.terrain = name;
    apply_settings();
    respond_json(response, knobs_response());
  }));

  http_.Get("/api/sensor_sets", [this](const httplib::Request&, httplib::Response& response) {
    json sets = json::array();
    for (const auto& preset : settings_.sensor_sets) {
      sets.push_back({ { "name", preset.name }, { "description", preset.description } });
    }
    respond_json(response, sets);
  });

  // Another sensor set starts the sensors and the state estimator again, which stops a moving vehicle for a moment.
  http_.Post("/api/sensor_set", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto name = body.at("name").get<std::string>();
    if (not find_sensor_set(settings_.sensor_sets, name)) {
      throw std::invalid_argument("unknown sensor set: " + name);
    }
    const std::scoped_lock lock{ simulation_mutex_ };
    settings_.sensor_set = name;
    apply_settings();
    respond_json(response, sensors_to_json(simulation_));
  }));

  // { "sensor": "gnss", "on": false } silences a sensor while the vehicle drives.
  http_.Post("/api/sensors", json_endpoint([this](const json& body, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    switch_sensor(simulation_, settings_, body.at("sensor").get<std::string>(), body.at("on").get<bool>());
    respond_json(response, sensors_to_json(simulation_));
  }));

  http_.Get("/api/terrain", [this](const httplib::Request&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    respond_json(response, terrain_to_json(active_terrain(settings_), settings_.terrain, terrain_version_));
  });

  // Installs a sampled elevation grid (a DEM that the client made from map tiles) on top of the active terrain. Removes
  // it with { "clear": true }. With { "extend": true }, the grid has the same heights as the grid before and more
  // ground around it: the vehicle drives on and keeps what it learned.
  http_.Post("/api/elevation", json_endpoint([this](const json& body, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    const bool extends = body.value("extend", false) and settings_.elevation_samples;
    if (body.value("clear", false)) {
      settings_.elevation_samples.reset();
    } else {
      auto grid = parse_height_grid(body);
      if (not grid) { return respond_error(response, 400, grid.error()); }
      settings_.elevation_samples = std::make_shared<const HeightGrid>(std::move(*grid));
    }
    if (extends) {
      extend_elevation();
    } else {
      apply_settings();
    }
    respond_json(response, { { "ok", true }, { "terrain_version", terrain_version_ } });
  }));

  http_.Post("/api/surface", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto name = body.at("name").get<std::string>();
    if (not find_surface(settings_.surfaces, name)) { throw std::invalid_argument("unknown surface: " + name); }
    const std::scoped_lock lock{ simulation_mutex_ };
    settings_.surface = name;
    apply_settings();
    respond_json(response, knobs_response());
  }));

  http_.Get("/api/surface", [this](const httplib::Request&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    respond_json(response, surface_to_json(active_surface(settings_), settings_.surface, terrain_version_));
  });

  http_.Get("/api/zones", [this](const httplib::Request&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    respond_json(response, { { "version", zones_version_ }, { "zones", zones_to_json(active_zones(settings_)) } });
  });

  // The zones of the session, all of them: the list replaces the zones that are active.
  http_.Post("/api/zones", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto request = parse_zone_request(body);
    if (not request) { return respond_error(response, 400, request.error()); }
    const std::scoped_lock lock{ simulation_mutex_ };
    auto zones = resolve_zones(*request, map_frame_);
    if (not zones) { return respond_error(response, 400, zones.error()); }
    change_zones(std::move(*zones));
    respond_json(response, { { "ok", true }, { "version", zones_version_ } });
  }));

  http_.Get("/api/costmap", [this](const httplib::Request&, httplib::Response& response) {
    // Only the version when the planner has no ground map.
    respond_json(response, planner_.read_map([](const std::optional<PlannerMap>& map, int version) {
      return map ? costmap_to_json(map->costmap(), version) : json{ { "version", version } };
    }));
  });

  http_.Get("/api/local_costmap", [this](const httplib::Request&, httplib::Response& response) {
    // Only the version when the guidance has no local map.
    const std::scoped_lock lock{ simulation_mutex_ };
    const auto* local = local_costmap();
    const int version = local_costmap_version_.observe(local, local_costmap_frame());
    respond_json(response,
      local != nullptr ? costmap_to_json(*local, version, local_costmap_frame()) : json{ { "version", version } });
  });

  http_.Post("/api/preset", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto scenario = find_scenario(settings_.scenarios, body.at("name").get<std::string>());
    if (not scenario) { throw std::invalid_argument("unknown preset"); }
    const std::scoped_lock lock{ simulation_mutex_ };
    load_scenario(*scenario);
    respond_json(response, { { "ok", true } });
  }));

  http_.Post("/api/action", json_endpoint([this](const json& body, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    perform_action(body.at("action").get<std::string>());
    respond_json(response, { { "ok", true }, { "paused", paused_ } });
  }));

  http_.Get("/api/course", [this](const httplib::Request&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    respond_json(response, course_to_json(simulation_, map_frame_, course_version_));
  });

  http_.Get("/api/stream", [this](const httplib::Request&, httplib::Response& response) {
    response.set_header("Cache-Control", "no-cache");
    auto last_sent = std::make_shared<std::uint64_t>(0);
    response.set_chunked_content_provider("text/event-stream", [this, last_sent](std::size_t, httplib::DataSink& sink) {
      std::string message;
      {
        std::unique_lock lock{ frame_mutex_ };
        frame_ready_.wait_for(lock, 1s, [&] { return stopping_ or frame_id_ != *last_sent; });
        if (stopping_) { return false; }
        if (frame_id_ == *last_sent) {
          message = ": keep-alive\n\n";
        } else {
          *last_sent = frame_id_;
          message = "data: " + frame_ + "\n\n";
        }
      }
      return sink.write(message.data(), message.size());
    });
  });
}

}// namespace app
