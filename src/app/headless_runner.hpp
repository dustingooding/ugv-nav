#pragma once

#include <optional>
#include <string>

#include "app/app_settings.hpp"

namespace control::app {

struct HeadlessOptions
{
  VehicleKind vehicle{ VehicleKind::ackermann };
  std::string scenario{ "s_curve" };
  std::optional<double> heading_deg;
  double speed{ 8.0 };
  double duration{ 120.0 };// long enough for a full lap of a closed scenario, also for the slower skid-steer
  std::optional<std::string> csv_path;
  // JSON waypoint file in the /api/waypoints format (local or geodetic). It replaces the scenario.
  std::optional<std::string> waypoints_path;
  // CSV file for one summary row of the run: what ran, its timing, its result and its tracking metrics.
  std::optional<std::string> summary_path;
};

// Runs a scenario faster than real time, prints a report and returns a process exit code: 0 when the vehicle reached
// every waypoint within tolerance, or met the heading and speed command.
auto run_headless(const AppSettings& settings, const HeadlessOptions& options) -> int;

}// namespace control::app
