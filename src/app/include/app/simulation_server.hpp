#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <stop_token>
#include <string>
#include <thread>

// Include Eigen-based headers before httplib.h. httplib.h includes <resolv.h>, and its `_res` macro breaks Eigen.
#include "app/app_settings.hpp"
#include "app/knobs.hpp"
#include "app/scenarios.hpp"
#include "app/telemetry.hpp"
#include "app/teleport.hpp"
#include "app/waypoint_input.hpp"
#include "planning/planner_thread.hpp"
#include "planning/route_supervisor.hpp"

#include <httplib.h>
#include <nlohmann/json.hpp>

namespace app {

using control::MapFrame;
using control::PathClosure;
using control::VehicleState;
using control::Waypoint;
using planning::PlannerThread;
using planning::RouteMode;
using planning::RouteSupervisor;

// Serves the browser UI (static files, a Server-Sent-Events telemetry stream, and JSON endpoints for knobs and commands)
// and runs a simulated vehicle. The threads are those of a vehicle:
// - the control side, with the guidance and the controller at the control rate. The simulated plant takes the place of
//   the vehicle here, and steps with the control side.
// - the planner, which gets requests and gives routes (see PlannerThread). The control side never waits for it.
class SimulationServer
{
public:
  SimulationServer(AppSettings settings, std::filesystem::path web_root);
  ~SimulationServer();

  SimulationServer(const SimulationServer&) = delete;
  auto operator=(const SimulationServer&) -> SimulationServer& = delete;

  auto run(const std::string& host, int port) -> bool;

private:
  void register_routes();
  void simulation_loop(const std::stop_token& stop);
  void publish_frame();
  void apply_settings();
  void extend_elevation();
  void load_scenario(const Scenario& scenario);
  void send_route(const WaypointRequest& request, RouteMode mode);
  void drop_plans();
  void change_zones(std::vector<costmap::Zone> zones);
  void after_route_applied();
  void exchange_with_planner();
  void report_to_planner();
  [[nodiscard]] auto local_costmap() const -> const costmap::Costmap*;
  // Where the frame of the local map lies in `map`.
  [[nodiscard]] auto local_costmap_frame() const -> control::FrameTransform;
  void set_gear(control::Gear gear);
  [[nodiscard]] auto gear() const -> control::Gear;
  void emergency_stop();
  [[nodiscard]] auto emergency_stopped() const -> bool;
  void perform_action(const std::string& action);
  void switch_vehicle(const std::string& choice);
  void go_to(const TeleportRequest& request);
  [[nodiscard]] auto vehicle_pose() const -> VehicleState;
  [[nodiscard]] auto knobs_response() const -> nlohmann::json;

  AppSettings settings_;
  KnobRegistry knobs_;
  std::filesystem::path web_root_;

  mutable std::mutex simulation_mutex_;
  AnySimulation simulation_;
  VehicleState start_pose_{};
  MapFrame map_frame_;
  bool paused_{ false };
  int course_version_{ 0 };
  int terrain_version_{ 0 };
  int zones_version_{ 0 };
  // The operator's routes pass the approval gate. The visualizer asks for approval; a checkbox sets auto-approve.
  RouteSupervisor supervisor_{ false };
  std::string planner_error_;// why the planner failed on the last request, when it did
  MapWindowVersion local_costmap_version_;// of the guidance's local map
  std::vector<costmap::GroundReading> unlearned_;// ground readings not yet sent to the planner
  std::chrono::steady_clock::time_point last_report_{};// when the server last reported to the planner
  int pending_version_{ 0 };// changes when a route starts or stops waiting for approval

  std::mutex frame_mutex_;
  std::condition_variable frame_ready_;
  std::string frame_;
  std::uint64_t frame_id_{ 0 };
  bool stopping_{ false };

  PlannerThread planner_;
  httplib::Server http_;
  std::jthread simulation_thread_;
};

}// namespace app
