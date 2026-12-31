#include "app/batch_runner.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <exception>
#include <mutex>
#include <optional>
#include <ostream>
#include <thread>

#include "app/configuration.hpp"
#include "config/document.hpp"

namespace app {

using config::ConfigError;
using config::Json;

namespace {
  auto parse_run(const Json& document, const std::string& path) -> BatchRun
  {
    if (not document.is_object()) { throw ConfigError(path + ": expected an object, found " + document.dump()); }
    BatchRun run;
    config::Reader reader{ document, path };
    reader.field("name", run.name);
    reader.field("set", run.set);
    reader.field("scenario", run.options.scenario);
    reader.field("waypoints", run.options.waypoints_path);
    reader.field("mission", run.options.mission_path);
    reader.field("heading", run.options.heading_deg);
    reader.field("speed", run.options.speed);
    reader.field("laps", run.options.laps);
    reader.field("duration", run.options.duration);
    reader.field("csv", run.options.csv_path);
    reader.refuse_unknown_keys();
    if (run.options.laps < 0) { throw ConfigError(config::member_path(path, "laps") + ": must be 0 or more"); }
    if (not(run.options.duration > 0.0) or not std::isfinite(run.options.duration)) {
      throw ConfigError(config::member_path(path, "duration") + ": must be positive");
    }
    return run;
  }

  auto settings_of(const Json& base, const BatchRun& run) -> AppSettings
  {
    auto document = base;
    for (const auto& [path, value] : run.set.items()) {
      config::merge(document, config::assignment_patch(path + "=" + value.dump()));
    }
    return settings_from_document(document);
  }

  template<typename T> auto or_null(const std::optional<T>& value) -> Json { return value ? Json(*value) : Json(nullptr); }

  auto to_json(const control::QpCheckTally& tally) -> Json
  {
    using control::QpStatus;
    using enum merit::Status;
    auto by_status = Json::object();
    for (const auto solver : { QpStatus::solved, QpStatus::solved_inaccurate, QpStatus::max_iterations }) {
      for (const auto check : { accepted, out_of_tolerance, missing_limit, too_large, invalid_data, invalid_call }) {
        const auto count = tally.count(solver, check);
        if (count > 0) { by_status[control::to_string(solver)][control::to_string(check)] = count; }
      }
    }
    return { { "checked", tally.checked() },
      { "rejected", tally.rejected() },
      { "longest_rejected_run", tally.longest_rejected_run() },
      { "by_status", by_status },
      { "solved_largest_residual_squared", tally.largest_residual_squared() },
      { "solved_largest_move", tally.largest_move() },
      { "solved_largest_distance", tally.largest_distance() } };
  }

  auto to_json(const HeadlessResult& result, const AppSettings& settings) -> Json
  {
    return { { "vehicle", result.vehicle },
      { "scenario", result.scenario },
      { "terrain", settings.terrain },
      { "surface", settings.surface },
      { "sensor_set", settings.sensor_set },
      { "seed", settings.simulation.seed },
      { "result", result.passed ? "PASS" : "FAIL" },
      { "route_traversable", or_null(result.route_traversable) },
      { "simulated_s", result.simulated_time },
      { "max_lateral_m", result.max_lateral },
      { "rms_lateral_m", result.rms_lateral },
      { "max_speed_error_mps", result.max_speed_error },
      { "waypoints_passed", result.waypoints_passed },
      { "first_lap_s", or_null(result.first_lap) },
      { "solver_failures", result.solver_failures },
      { "qp_check", result.qp_check ? to_json(*result.qp_check) : Json(nullptr) },
      { "emergency_stopped", result.emergency_stopped },
      { "rolled_over", result.rolled_over } };
  }

  // The result of a run, or its error.
  auto outcome_of(const Json& base, const BatchRun& run) -> Json
  {
    try {
      const auto settings = settings_of(base, run);
      std::ostream no_report{ nullptr };
      return to_json(run_headless(settings, run.options, no_report), settings);
    } catch (const std::exception& failure) {
      return { { "error", failure.what() } };
    }
  }

  // Writes the lines in the order of the runs, each when all lines before it are there.
  class OrderedLines
  {
  public:
    OrderedLines(std::size_t count, std::ostream& out) : waiting_(count), out_{ out } {}

    void add(std::size_t index, std::string line)
    {
      const std::scoped_lock lock{ mutex_ };
      waiting_[index] = std::move(line);
      for (; next_ < waiting_.size() and waiting_[next_]; ++next_) {
        out_ << *waiting_[next_] << '\n';
        waiting_[next_]->clear();
      }
      out_.flush();
    }

  private:
    std::mutex mutex_;
    std::vector<std::optional<std::string>> waiting_;
    std::size_t next_{ 0 };
    std::ostream& out_;
  };
}// namespace

auto parse_batch(const Json& document) -> std::vector<BatchRun>
{
  if (not document.is_array()) { throw ConfigError("batch: expected a list of runs, found " + config::type_name(document)); }
  std::vector<BatchRun> runs;
  for (const auto& run : document) { runs.push_back(parse_run(run, config::element_path("batch", runs.size()))); }
  return runs;
}

auto run_batch(const Json& base, const std::vector<BatchRun>& runs, int jobs, std::ostream& results) -> bool
{
  OrderedLines lines{ runs.size(), results };
  std::atomic<std::size_t> next{ 0 };
  std::atomic<bool> all_ran{ true };
  const auto work = [&] {
    for (std::size_t index = next++; index < runs.size(); index = next++) {
      auto line = outcome_of(base, runs[index]);
      if (line.contains("error")) { all_ran = false; }
      line["run"] = index;
      if (not runs[index].name.empty()) { line["name"] = runs[index].name; }
      lines.add(index, line.dump());
    }
  };
  {
    std::vector<std::jthread> workers;
    const auto count = std::min(static_cast<std::size_t>(std::max(1, jobs)), runs.size());
    for (std::size_t worker = 0; worker < count; ++worker) { workers.emplace_back(work); }
  }
  return all_ran;
}

}// namespace app
