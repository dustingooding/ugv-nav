#pragma once

#include <iosfwd>
#include <string>
#include <vector>

#include "app/headless_runner.hpp"
#include "config/fields.hpp"

namespace app {

// One run of a batch: what it drives, and the configuration values in which it differs from the others.
struct BatchRun
{
  std::string name;// for the reader of the results. Empty: none
  // Dotted paths of the configuration document with their values, as in
  // { "vehicles.f150.mpc.grip_margin": 0.8, "simulation.seed": 3 }. They win over the configuration of the batch.
  config::Json set = config::Json::object();
  HeadlessOptions options{};
};

// The runs of a batch document: a list of objects, each with the optional members name, set, scenario, waypoints, mission,
// heading [deg], speed [m/s], laps, duration [s] and csv. They have the meaning of the command line options with those
// names. Throws config::ConfigError for another member or a wrong value, with its path.
auto parse_batch(const config::Json& document) -> std::vector<BatchRun>;

// Runs a batch on `jobs` threads. Writes one line of JSON for each run to `results`, in the order of the batch, as soon as
// the run and all runs before it end. A run that cannot start gives a line with its error, and the others go on. The
// results do not depend on the number of jobs. `base` is the configuration document of all runs.
// Returns whether every run ran, passed or not.
auto run_batch(const config::Json& base, const std::vector<BatchRun>& runs, int jobs, std::ostream& results) -> bool;

}// namespace app
