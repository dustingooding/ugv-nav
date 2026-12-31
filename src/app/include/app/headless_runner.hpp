#pragma once

#include <cstddef>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

#include "app/app_settings.hpp"
#include "control/qp_check.hpp"

namespace app {

struct HeadlessOptions
{
  std::string scenario{ "s_curve" };
  std::optional<double> heading_deg;
  std::optional<double> speed;// for heading_deg; empty: the cruise speed of the vehicle
  // On a closed course: the laps after which the run ends, once it passed the first waypoints of the next lap. 0 runs
  // the whole duration.
  int laps{ 1 };
  double duration{ 120.0 };// long enough for a full lap of a closed scenario, also for the slower skid-steer
  std::optional<std::string> csv_path;
  // JSON waypoint file in the /api/waypoints format (local or geodetic). It replaces the scenario.
  std::optional<std::string> waypoints_path;
  // JSON operator mission (see parse_operator_mission). It replaces the scenario and the waypoint file.
  std::optional<std::string> mission_path;
  // CSV file for one summary row of the run: what ran, its timing, its result and its tracking metrics.
  std::optional<std::string> summary_path;
  // The configuration layers over the shipped files, for the summary: the directory when it is not the shipped one,
  // then the overlays and the assignments in order.
  std::vector<std::string> config_layers;
};

// What a run gave. The errors are those of the true vehicle, over all control cycles.
struct HeadlessResult
{
  std::string vehicle;// see vehicle_label
  std::string scenario;// its name, the path of the waypoint or mission file, or "heading"
  bool passed{};
  // Whether the planner judges the route traversable. Empty for a mission and for a heading command.
  std::optional<bool> route_traversable;
  double simulated_time{};// [s]
  double max_lateral{};// [m]
  double rms_lateral{};// [m]
  double max_speed_error{};// [m/s]
  std::size_t waypoints_passed{};// on the last route
  std::optional<double> first_lap{};// [s] when the vehicle first closed a lap of a closed course
  int solver_failures{};
  std::optional<control::QpCheckTally> qp_check;// empty when the check of the QP solutions is off
  bool emergency_stopped{};// latched at the end of the run
  bool rolled_over{};// the vehicle tipped over, which ended the run
};

// Runs a scenario faster than real time and prints a report to `out`. A run passes when the vehicle reached every
// waypoint within tolerance, or met the heading and speed command within settings.headless and drove over no lethal
// ground. A vehicle that rolls over ends its run, and the run fails. An operator mission passes when every step did
// what it states and the vehicle reached every required waypoint of every route within tolerance. Throws
// std::invalid_argument for a scenario or a file that it cannot use. Runs on separate settings can go in parallel
// threads.
auto run_headless(const AppSettings& settings, const HeadlessOptions& options, std::ostream& out) -> HeadlessResult;

}// namespace app
