#pragma once

#include <algorithm>
#include <cstddef>
#include <expected>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <format>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include <nlohmann/json.hpp>

#include "app/app_settings.hpp"
#include "app/waypoint_input.hpp"
#include "app/zone_input.hpp"
#include "control/guidance_runner.hpp"
#include "control/geodesy.hpp"
#include "planning/route_gate.hpp"
#include "planning/supervisor.hpp"
#include "sim/gnss_receiver.hpp"

namespace app {

using planning::PlannerMap;
using planning::RouteMode;
using planning::RouteRequest;
using planning::Supervisor;

// What a wait step waits for.
enum class MissionEvent { arrived, parked, pending, blocked, breach, clear };

struct GearStep
{
  control::Gear gear{};
};

struct RouteStep
{
  WaypointRequest request;
  RouteMode mode{ RouteMode::replace };
};

struct WaitStep
{
  MissionEvent event{};
};

struct WaitSecondsStep
{
  double seconds{};
};

struct AutoApproveStep
{
  bool auto_approve{};
};

// Approves the pending route, or rejects it.
struct ApproveStep
{
  bool approve{};
};

// Engages the emergency stop, or releases it (see GuidanceRunner::emergency_stop).
struct EmergencyStopStep
{
  bool engage{};
};

// Replaces the zones, while the vehicle drives (see declare_zones).
struct ZonesStep
{
  ZoneRequest request;
};

// Starts a scripted fault of the GNSS receiver: a jump of the fixes [m] (east, north), an outage, or a kind of fix.
// Without a duration [s], it lasts to the end of the run.
struct GnssFaultStep
{
  sim::GnssFaultKind kind{};
  Eigen::Vector2d jump{ Eigen::Vector2d::Zero() };
  control::GnssFix fix{};
  std::optional<double> duration;
};

// Silences sensors and lets sensors speak (see sim::VehicleSensor). The navigation filter counts as one.
struct SensorsStep
{
  std::map<sim::VehicleSensor, bool> speaks;
};

// Checks the planner's verdict in the preview of the last route sent.
struct ExpectVerdictStep
{
  bool traversable{};
};

using MissionStep = std::variant<GearStep,
  RouteStep,
  WaitStep,
  WaitSecondsStep,
  AutoApproveStep,
  ApproveStep,
  ExpectVerdictStep,
  EmergencyStopStep,
  ZonesStep,
  GnssFaultStep,
  SensorsStep>;

// Reads an operator mission: an object with "steps", a list of objects with one key each that names the step: "gear"
// ("park" or "drive"), "waypoints" (points as /api/waypoints takes them, with optional "frame", "closed" and "mode"
// ("replace" or "append")), "zones" (as /api/zones takes them, with an optional "frame"), "wait" ("arrived", "parked",
// "pending", "blocked", "breach" or "clear" (of the zones)), "wait_s" (seconds), "auto_approve" (a boolean), "approve"
// (true approves the pending route, false rejects it), "expect_verdict" ("traversable" or "impassable"),
// "emergency_stop" (true engages the emergency stop, false releases it), "sensors" (an object with the names of
// sensors, true or false for each) and "gnss_fault" (an object with one of "jump" (an east and a north offset [m]),
// "outage" (true) or "fix" ("code_only", "rtk_float" or "rtk_fixed"), and an optional "duration_s").
auto parse_operator_mission(const nlohmann::json& mission) -> std::expected<std::vector<MissionStep>, std::string>;

// The step as one line for the report.
auto describe_step(const MissionStep& step) -> std::string;

// What happened to a step: when it started and ended, and whether it did what it states.
struct StepOutcome
{
  std::string description;
  double started{};
  double ended{};
  bool met{};
  std::string note;
};

// Runs the steps of an operator mission on a simulated vehicle, through the approval gate of a Supervisor. Auto-approve
// is on until a step sets it off. A step that does not wait ends when it starts. A wait ends when its event comes.
class OperatorMissionRunner
{
public:
  OperatorMissionRunner(std::vector<MissionStep> steps, control::MapFrame map_frame)
    : steps_{ std::move(steps) }, map_frame_{ std::move(map_frame) }
  {}

  // Runs the steps that are due: each step in order until a wait whose event has not come. Call it before each
  // simulation step. First, the supervisor replans after a block or a hold.
  template<typename Simulation> void advance(Simulation& simulation)
  {
    (void)supervisor_.replan(simulation);
    while (not finished()) {
      const double now = simulation.time();
      if (not started_) {
        started_ = now;
        if (not std::holds_alternative<WaitStep>(steps_[next_]) and not std::holds_alternative<WaitSecondsStep>(steps_[next_])) {
          auto [met, note] = run(simulation, steps_[next_]);
          end_step(now, met, std::move(note));
          continue;
        }
      }
      if (not wait_over(simulation, steps_[next_], now)) { return; }
      end_step(now, true, {});
    }
  }

  // Gets the planner's verdict on the impasse reports of the last step. Call it when the run stops.
  template<typename Simulation> void judge_reports(const Simulation& simulation)
  {
    supervisor_.judge_reports(simulation);
  }

  // The wait that did not end, as an outcome that is not met, at `time`. Call it when the run stops.
  void stop(double time)
  {
    if (finished()) { return; }
    outcomes_.push_back({ .description = describe_step(steps_[next_]),
      .started = started_.value_or(time),
      .ended = time,
      .met = false,
      .note = "not met before the end of the run" });
    next_ = steps_.size();
  }

  [[nodiscard]] auto finished() const -> bool { return next_ == steps_.size(); }
  [[nodiscard]] auto outcomes() const -> const std::vector<StepOutcome>& { return outcomes_; }
  // True when every step ran and did what it states.
  [[nodiscard]] auto passed() const -> bool
  {
    return finished() and std::ranges::all_of(outcomes_, &StepOutcome::met);
  }
  [[nodiscard]] auto supervisor() const -> const Supervisor& { return supervisor_; }
  // The settings of the simulation. The planner judges each route of the mission on their traversability map.
  void set_world(AppSettings settings)
  {
    supervisor_.set_map(PlannerMap::build(planner_world(settings)));
    settings_ = std::move(settings);
  }

private:
  struct Result
  {
    bool met{};
    std::string note;
  };

  void end_step(double time, bool met, std::string note)
  {
    outcomes_.push_back({ .description = describe_step(steps_[next_]),
      .started = *started_,
      .ended = time,
      .met = met,
      .note = std::move(note) });
    started_.reset();
    ++next_;
  }

  template<typename Simulation> auto wait_over(const Simulation& simulation, const MissionStep& step, double now) const
    -> bool
  {
    if (const auto* seconds = std::get_if<WaitSecondsStep>(&step)) { return now - *started_ >= seconds->seconds - 1e-9; }
    const auto& status = simulation.guidance().status();
    switch (std::get<WaitStep>(step).event) {
    case MissionEvent::arrived:
      return status.arrived;
    case MissionEvent::parked:
      return status.parked;
    case MissionEvent::pending:
      return supervisor_.gate().pending().has_value();
    case MissionEvent::blocked:
      return status.held_short;
    case MissionEvent::breach:
      return status.zone_breach.has_value();
    case MissionEvent::clear:
      return not status.zone_breach.has_value();
    }
    return false;
  }

  template<typename Simulation> auto run(Simulation& simulation, const MissionStep& step) -> Result
  {
    return std::visit(
      [&](const auto& item) -> Result {
        using Step = std::decay_t<decltype(item)>;
        if constexpr (std::is_same_v<Step, GearStep>) {
          try {
            simulation.set_gear(item.gear);
          } catch (const std::logic_error& refused) {
            return { false, refused.what() };
          }
          return { true, {} };
        } else if constexpr (std::is_same_v<Step, EmergencyStopStep>) {
          if (item.engage) {
            simulation.emergency_stop();
          } else {
            simulation.release_emergency_stop();
          }
          return { true, {} };
        } else if constexpr (std::is_same_v<Step, RouteStep>) {
          return send(simulation, item);
        } else if constexpr (std::is_same_v<Step, ZonesStep>) {
          return change_zones(simulation, item);
        } else if constexpr (std::is_same_v<Step, AutoApproveStep>) {
          supervisor_.set_auto_approve(item.auto_approve);
          return { true, {} };
        } else if constexpr (std::is_same_v<Step, ApproveStep>) {
          if (item.approve) {
            return supervisor_.approve(simulation) ? Result{ true, {} } : Result{ false, "no route waits for approval" };
          }
          return supervisor_.reject() ? Result{ true, {} } : Result{ false, "no route waits for approval" };
        } else if constexpr (std::is_same_v<Step, ExpectVerdictStep>) {
          return check_verdict(item);
        } else if constexpr (std::is_same_v<Step, GnssFaultStep>) {
          const double now = simulation.time();
          const sim::GnssFault fault{ .kind = item.kind,
            .jump = item.jump,
            .fix = item.fix,
            .start = now,
            .end = item.duration ? now + *item.duration : std::numeric_limits<double>::infinity() };
          if (not simulation.add_gnss_fault(fault)) { return { false, "the vehicle has no GNSS receiver that takes this fault" }; }
          return { true, {} };
        } else if constexpr (std::is_same_v<Step, SensorsStep>) {
          auto silent = simulation.config().silent_sensors;
          for (const auto& [sensor, on] : item.speaks) {
            if (not simulation.has_sensor(sensor)) { return { false, "the vehicle has no such sensor" }; }
            if (on) {
              silent.erase(sensor);
            } else {
              silent.insert(sensor);
            }
          }
          simulation.set_silent_sensors(std::move(silent));
          return { true, {} };
        } else {
          return { false, "a wait does not run" };
        }
      },
      step);
  }

  template<typename Simulation> auto send(Simulation& simulation, const RouteStep& step) -> Result
  {
    try {
      const bool taken = supervisor_.send(
        simulation, RouteRequest{ .waypoints = resolve_waypoints(step.request, map_frame_), .closure = step.request.closure, .mode = step.mode,
                      .most_offset = step.request.most_offset });
      return { true, std::string{ taken ? "taken" : "waits for approval" } + search_note() };
    } catch (const std::invalid_argument& error) {
      return { false, error.what() };
    }
  }

  template<typename Simulation> auto change_zones(Simulation& simulation, const ZonesStep& step) -> Result
  {
    if (not settings_) { return { false, "the mission has no settings to change" }; }
    auto zones = resolve_zones(step.request, map_frame_);
    if (not zones) { return { false, zones.error() }; }
    declare_zones(*settings_, std::move(*zones));
    install_zones(simulation, *settings_);
    supervisor_.change_zones(simulation, PlannerMap::build(planner_world(*settings_)));
    return { true, {} };
  }

  // The legs that route search changed in the last preview, with the length that it added. Empty when none.
  [[nodiscard]] auto search_note() const -> std::string
  {
    const auto& legs = supervisor_.last_preview()->shaped_legs;
    if (legs.empty()) { return {}; }
    double added = 0.0;
    for (const auto& leg : legs) { added += leg.added_length; }
    const auto count = legs.size() == 1 ? std::string{ "a leg" } : std::format("{} legs", legs.size());
    return std::format(", route search changed {} (+{:.1f} m)", count, added);
  }

  [[nodiscard]] auto check_verdict(const ExpectVerdictStep& step) const -> Result
  {
    const auto& preview = supervisor_.last_preview();
    if (not preview) { return { false, "no route was sent" }; }
    const bool traversable = preview->traversable();
    return { traversable == step.traversable, traversable ? "traversable" : "impassable" };
  }

  std::vector<MissionStep> steps_;
  control::MapFrame map_frame_;
  std::optional<AppSettings> settings_;
  Supervisor supervisor_{ true };
  std::size_t next_{ 0 };
  std::optional<double> started_;
  std::vector<StepOutcome> outcomes_;
};

}// namespace app
