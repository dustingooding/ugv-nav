#pragma once

#include <optional>
#include <string>
#include <vector>

#include "app/app_settings.hpp"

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

// Runs a scenario faster than real time, prints a report and returns a process exit code: 0 when the vehicle reached
// every waypoint within tolerance, or met the heading and speed command within settings.headless. An operator mission
// passes when every step did what it states and the vehicle reached every required waypoint of every route within
// tolerance.
auto run_headless(const AppSettings& settings, const HeadlessOptions& options) -> int;

}// namespace app
