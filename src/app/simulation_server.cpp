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
#include "app/surfaces.hpp"
#include "app/telemetry.hpp"
#include "app/terrains.hpp"

namespace app {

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
  };
}// namespace

SimulationServer::SimulationServer(AppSettings settings, std::filesystem::path web_root)
  : settings_{ std::move(settings) }, web_root_{ std::move(web_root) }, simulation_{ make_simulation(settings_, {}) },
    map_frame_{ settings_.datum }
{
  if (const auto initial = find_scenario(settings_.scenarios, "circuit")) { load_scenario(*initial); }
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
            while (pending_time >= dt) {
              simulation.step();
              pending_time -= dt;
            }
          },
          simulation_);
      } else {
        pending_time = 0.0;
      }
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
  ++course_version_;
}

auto SimulationServer::vehicle_pose() const -> VehicleState
{
  return std::visit([](const auto& simulation) { return vehicle_of(simulation).state(); }, simulation_);
}

void SimulationServer::load_scenario(const Scenario& scenario)
{
  start_pose_ = start_pose(scenario);
  std::visit(
    [&](auto& simulation) {
      simulation.reset(start_pose_);
      simulation.follow_waypoints(scenario.waypoints, scenario.closure);
    },
    simulation_);
  ++course_version_;
}

// Builds the simulation again for another vehicle type at the current pose, and keeps the active guidance.
void SimulationServer::switch_vehicle(const std::string& vehicle)
{
  if (vehicle == settings_.vehicle) { return; }
  auto pose = vehicle_pose();
  pose.speed = 0.0;
  auto guidance = std::visit(
    [](const auto& simulation) {
      const auto& mission = simulation.mission();
      return Guidance{ .mode = simulation.mode(),
        .heading = simulation.heading_command(),
        .waypoints = mission ? mission->course().waypoints() : std::vector<Waypoint>{},
        .closure = path_closure(mission and mission->course().path().is_closed()) };
    },
    simulation_);

  settings_.vehicle = vehicle;
  simulation_ = make_simulation(settings_, pose);
  std::visit(
    [&](auto& simulation) {
      if (guidance.mode == GuidanceMode::waypoints and guidance.waypoints.size() >= 2) {
        simulation.follow_waypoints(guidance.waypoints, guidance.closure);
      } else {
        guidance.heading.speed = std::min(guidance.heading.speed,
          setup_for<std::decay_t<decltype(simulation)>>(settings_).plant.longitudinal.max_speed);
        simulation.command_heading_speed(guidance.heading);
      }
    },
    simulation_);
  ++course_version_;
}

void SimulationServer::follow_custom_waypoints(std::vector<Waypoint> waypoints, PathClosure closure)
{
  const auto state = vehicle_pose();
  constexpr double start_gap = 1.0;
  // An open course starts from the vehicle position, so the vehicle does not miss the first objective at once.
  if (not is_closed(closure) and not waypoints.empty()
      and std::hypot(waypoints.front().x - state.x, waypoints.front().y - state.y) > start_gap) {
    waypoints.insert(waypoints.begin(), Waypoint{ .x = state.x, .y = state.y });
  }
  std::visit([&](auto& simulation) { simulation.follow_waypoints(waypoints, closure); }, simulation_);
  if (waypoints.size() >= 2) {
    start_pose_ = start_pose(Scenario{ .name = {}, .description = {}, .waypoints = waypoints, .closure = closure });
  }
  ++course_version_;
}

// A new datum makes the map-frame pose of the vehicle invalid, so the vehicle starts again at the start of the course.
void SimulationServer::follow_requested_waypoints(const WaypointRequest& request)
{
  auto resolved = resolve_waypoints(request, map_frame_);
  if (not resolved.datum_changed) {
    follow_custom_waypoints(std::move(resolved.points), request.closure);
    return;
  }
  map_frame_ = resolved.map_frame;
  const Scenario course{
    .name = {}, .description = {}, .waypoints = std::move(resolved.points), .closure = request.closure
  };
  load_scenario(course);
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

  http_.Post("/api/waypoints", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto request = parse_waypoint_request(body);
    if (not request) { return respond_error(response, 400, request.error()); }
    const std::scoped_lock lock{ simulation_mutex_ };
    follow_requested_waypoints(*request);
    respond_json(response, { { "ok", true }, { "datum", geodetic_to_json(map_frame_.origin()) } });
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

  http_.Post("/api/vehicle", json_endpoint([this](const json& body, httplib::Response& response) {
    const auto vehicle = body.at("kind").get<std::string>();
    if (not settings_.vehicles.contains(vehicle)) { throw std::invalid_argument("unknown vehicle: " + vehicle); }
    const std::scoped_lock lock{ simulation_mutex_ };
    switch_vehicle(vehicle);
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

  http_.Get("/api/terrain", [this](const httplib::Request&, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    respond_json(response, terrain_to_json(active_terrain(settings_), settings_.terrain, terrain_version_));
  });

  // Installs a sampled elevation grid (a DEM that the client made from map tiles) on top of the active terrain. Removes
  // it with { "clear": true }.
  http_.Post("/api/elevation", json_endpoint([this](const json& body, httplib::Response& response) {
    const std::scoped_lock lock{ simulation_mutex_ };
    if (body.value("clear", false)) {
      settings_.elevation_samples.reset();
    } else {
      auto grid = parse_height_grid(body);
      if (not grid) { return respond_error(response, 400, grid.error()); }
      settings_.elevation_samples = std::make_shared<const HeightGrid>(std::move(*grid));
    }
    apply_settings();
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
