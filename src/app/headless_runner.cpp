#include "app/headless_runner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <format>
#include <fstream>
#include <iterator>
#include <numbers>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>

#include <Eigen/Dense>

#include "app/operator_mission.hpp"
#include "app/scenarios.hpp"
#include "app/sensor_switches.hpp"
#include "app/waypoint_input.hpp"
#include "planning/planner_map.hpp"

namespace app {

using control::Course;
using control::find_impasse;
using control::GeodeticPosition;
using control::Impasse;
using control::ImpasseEvidenceKind;
using control::ImpasseKind;
using control::is_closed;
using control::MapFrame;
using control::WaypointRecord;
using planning::RouteVerdict;
using sim::ContactMode;

namespace {
// The ground readings that went onto the planner's map, and the least grip that the map then holds where the vehicle
// learned it.
void report_learned_ground(std::ostream& out, const Supervisor& supervisor)
{
  if (supervisor.readings_learned() == 0) { return; }
  out << std::format("ground readings on the planner's map: {}", supervisor.readings_learned());
  const auto& map = supervisor.planner().map();
  if (const auto least = map ? map->learned().least_grip(0.5) : std::nullopt) {
    out << std::format(", least grip learned {:.2f} (confidence {:.2f}) at ({:.1f}, {:.1f}) m",
      least->grip.value,
      least->grip.confidence,
      least->center.x,
      least->center.y);
  }
  out << '\n';
}

  constexpr double radians_to_degrees = 180.0 / std::numbers::pi;

  struct RunStatistics
  {
    double max_lateral{ 0.0 };
    double sum_squared_lateral{ 0.0 };
    double max_assembly_ms{ 0.0 };
    double sum_assembly_ms{ 0.0 };
    double max_solve_ms{ 0.0 };
    double sum_solve_ms{ 0.0 };
    double max_check_ms{ 0.0 };
    double sum_check_ms{ 0.0 };
    double max_compute_ms{ 0.0 };// worst-case total controller time: the real-time WCET
    // Over MAVLink: the companion's time to parse the telemetry and encode the setpoint, each control cycle.
    std::optional<double> max_link_ms;
    double sum_link_ms{ 0.0 };
    // Of the state estimator, each control cycle.
    std::optional<double> max_estimator_ms;
    double sum_estimator_ms{ 0.0 };
    int deadline_misses{ 0 };
    int solver_failures{ 0 };
    int control_samples{ 0 };
    double max_abs_grade{ 0.0 };
    double max_speed_error{ 0.0 };
    // [m] How far the guidance took the vehicle beside its route, onto cheaper ground.
    double most_left_shift{ 0.0 };
    double most_right_shift{ 0.0 };
    // Of an estimate that comes from sensors:
    std::optional<double> max_position_deviation;// [m]
    double max_position_error{ 0.0 };// [m] from the true position at the time of the estimate
    struct TimedPosition
    {
      double time{};// [s]
      Eigen::Vector2d position;// [m]
    };
    std::deque<TimedPosition> true_positions;// of the last second
    int dead_reckoning_samples{ 0 };
    int rejected_fixes{ 0 };
    int position_resets{ 0 };
    std::optional<double> gate_stopped_at;// [s] when the command gate first stopped the vehicle
    std::optional<double> backup_since;// [s] when the backup of the navigation filter first took over

    void remember_true_position(double time, const Eigen::Vector2d& position)
    {
      constexpr double longest_age{ 1.0 };// [s] of an estimate
      true_positions.push_back({ .time = time, .position = position });
      while (true_positions.front().time < time - longest_age) { true_positions.pop_front(); }
    }

    // The true position at `time` [s], between the recorded ones. Empty for a time out of their range.
    [[nodiscard]] auto true_position_at(double time) const -> std::optional<Eigen::Vector2d>
    {
      const auto later = std::ranges::lower_bound(true_positions, time, {}, &TimedPosition::time);
      if (later == true_positions.end()) { return std::nullopt; }
      if (later->time == time) { return later->position; }
      if (later == true_positions.begin()) { return std::nullopt; }
      const auto& earlier = *std::prev(later);
      const double share = (time - earlier.time) / (later->time - earlier.time);
      return earlier.position + share * (later->position - earlier.position);
    }

    template<typename Simulation> void record_estimate(const Simulation& simulation)
    {
      const auto& estimate = simulation.last_estimate();
      if (not estimate or estimate->position_source == control::PositionSource::ground_truth
          or (estimate->position_source == control::PositionSource::external_filter and not estimate->from_backup)) {
        return;
      }
      if (estimate->from_backup and not backup_since) { backup_since = simulation.time(); }
      const auto& state = vehicle_of(simulation).state();
      max_position_deviation = std::max(max_position_deviation.value_or(0.0), estimate->position_standard_deviation());
      remember_true_position(simulation.time(), { state.x, state.y });
      if (const auto truth = true_position_at(estimate->valid_at)) {
        const Eigen::Vector2d estimated{ estimate->state.x, estimate->state.y };
        max_position_error = std::max(max_position_error, (*truth - estimated).norm());
      }
      dead_reckoning_samples += estimate->status.position == control::EstimateStatus::dead_reckoning ? 1 : 0;
      if (estimate->from_backup) { return; }
      rejected_fixes = estimate->rejected_fixes;
      position_resets = estimate->position_resets;
    }

    template<typename Simulation> void record(const Simulation& simulation, double budget_ms)
    {
      const auto& gate = simulation.command_gate();
      if (gate and gate->is_stopping() and not gate_stopped_at) { gate_stopped_at = simulation.time(); }
      const double lateral = std::abs(simulation.errors().lateral);
      const auto& diagnostics = simulation.last_output().diagnostics;
      max_lateral = std::max(max_lateral, lateral);
      sum_squared_lateral += lateral * lateral;
      max_assembly_ms = std::max(max_assembly_ms, diagnostics.assembly_time_ms);
      sum_assembly_ms += diagnostics.assembly_time_ms;
      max_solve_ms = std::max(max_solve_ms, diagnostics.solve_time_ms);
      sum_solve_ms += diagnostics.solve_time_ms;
      max_check_ms = std::max(max_check_ms, diagnostics.check_time_ms);
      sum_check_ms += diagnostics.check_time_ms;
      double cycle_ms = diagnostics.compute_time_ms();
      if constexpr (sim::TakesCompanionTime<std::remove_cvref_t<decltype(simulation.link())>>) {
        const double link_ms = simulation.link().companion_cpu_ms();
        max_link_ms = std::max(max_link_ms.value_or(0.0), link_ms);
        sum_link_ms += link_ms;
        cycle_ms += link_ms;
      }
      if (const auto estimator_ms = simulation.estimator_cpu_ms()) {
        max_estimator_ms = std::max(max_estimator_ms.value_or(0.0), *estimator_ms);
        sum_estimator_ms += *estimator_ms;
        cycle_ms += *estimator_ms;
      }
      max_compute_ms = std::max(max_compute_ms, cycle_ms);
      deadline_misses += cycle_ms > budget_ms ? 1 : 0;
      solver_failures += is_usable(diagnostics.status) ? 0 : 1;
      ++control_samples;
      const auto& state = vehicle_of(simulation).state();
      max_abs_grade =
        std::max(max_abs_grade, std::abs(vehicle_of(simulation).terrain().slope_along(state.x, state.y, state.yaw)));
      max_speed_error = std::max(max_speed_error, std::abs(simulation.errors().speed));
      const double shift = simulation.guidance().status().shift;
      most_left_shift = std::max(most_left_shift, shift);
      most_right_shift = std::max(most_right_shift, -shift);
      record_estimate(simulation);
    }
  };

  void write_csv_header(std::ostream& csv)
  {
    csv << "t,x,y,yaw,speed,turn,acceleration,cmd_turn,cmd_acceleration,target_"
           "yaw,target_speed,"
           "lateral_error,heading_error,speed_error,solve_ms,qp_iterations,"
           "elevation,grade,net_acceleration,estimated_load,estimated_grip,wheel_speed,front_contact,rear_contact,"
           "speed_setpoint,turn_response,"
           "estimated_x,estimated_y,position_deviation,heading_deviation,speed_deviation,"
           "position_status,heading_status,speed_status,"
           "qp_status,qp_check,qp_residual_squared,qp_move,qp_distance\n";
  }

  // The telemetry file of the options with its header, or a closed file without one.
  auto open_csv(const HeadlessOptions& options) -> std::ofstream
  {
    if (not options.csv_path) { return {}; }
    std::ofstream csv{ *options.csv_path };
    if (not csv) { throw std::invalid_argument("cannot write CSV file " + *options.csv_path); }
    write_csv_header(csv);
    return csv;
  }

  auto contact_mode_name(ContactMode mode) -> std::string_view
  {
    switch (mode) {
    case ContactMode::grips:
      return "grips";
    case ContactMode::slides:
      return "slides";
    case ContactMode::spins:
      return "spins";
    case ContactMode::locks:
      return "locks";
    }
    return "";
  }

  // How each axle met the ground, for a plant on axles. Empty for other plants.
  template<typename Plant> auto axle_contact_columns(const Plant& plant) -> std::string
  {
    if constexpr (sim::HasAxleContacts<Plant>) {
      const auto& modes = plant.axle_contact_modes();
      return std::format("{},{}", contact_mode_name(modes.front), contact_mode_name(modes.rear));
    } else {
      return ",";
    }
  }

  // The speed setpoint of a drive that holds a speed. Empty for other drives.
  template<typename Simulation> auto speed_setpoint_column(const Simulation& simulation) -> std::string
  {
    if constexpr (VehicleTypeOf<Simulation>::speed_driven) {
      return std::format("{:.4f}", simulation.drive_command().speed);
    } else {
      return "";
    }
  }

  // The estimate that the control side drives by. Empty before the first one.
  auto estimate_columns(const std::optional<control::StateEstimate>& estimate) -> std::string
  {
    if (not estimate) { return ",,,,,,,"; }
    return std::format("{:.4f},{:.4f},{:.4f},{:.5f},{:.4f},{},{},{}",
      estimate->state.x,
      estimate->state.y,
      estimate->position_standard_deviation(),
      std::sqrt(estimate->pose_covariance(2, 2)),
      std::sqrt(estimate->speed_variance),
      to_string(estimate->status.position),
      to_string(estimate->status.heading),
      to_string(estimate->status.speed));
  }

  // What the check found in the solution of the last cycle. Empty without a check, and in part without a finding.
  auto qp_check_columns(const control::SolverDiagnostics& diagnostics) -> std::string
  {
    if (not diagnostics.check) { return ",,,,"; }
    const auto& check = *diagnostics.check;
    const auto statuses = std::format("{},{}", to_string(diagnostics.status), control::to_string(check.status));
    if (not check.finding) { return statuses + ",,,"; }
    return std::format("{},{:.3e},{:.3e},{:.3e}",
      statuses,
      check.finding->residual_squared,
      check.finding->largest_move,
      check.finding->distance());
  }

  template<typename Simulation> void write_csv_row(std::ostream& csv, const Simulation& simulation)
  {
    const auto& state = vehicle_of(simulation).state();
    const auto& actuators = vehicle_of(simulation).actuators();
    // Before the first control cycle, the reference is empty.
    const auto& points = simulation.reference().points;
    const auto target = points.empty() ? control::ReferencePoint{} : points.front();
    const auto& diagnostics = simulation.last_output().diagnostics;
    const auto ground = simulation.ground();
    const auto& terrain = vehicle_of(simulation).terrain();
    csv << std::format(
      "{:.3f},{:.4f},{:.4f},{:.5f},{:.4f},{:.5f},{:.4f},{:.5f},{:.4f},{:.5f},{:"
      ".4f},{:.4f},{:.5f},{:.4f},{:.3f},{},"
      "{:.3f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{},{},{:.4f},{},{}\n",
      simulation.time(),
      state.x,
      state.y,
      state.yaw,
      state.speed,
      actuators.turn,
      actuators.acceleration,
      simulation.command().turn,
      simulation.command().acceleration,
      target.yaw,
      target.speed,
      simulation.errors().lateral,
      simulation.errors().heading,
      simulation.errors().speed,
      diagnostics.solve_time_ms,
      diagnostics.iterations,
      terrain.height(state.x, state.y),
      terrain.slope_along(state.x, state.y, state.yaw),
      vehicle_of(simulation).net_acceleration(),
      ground.resistance,
      ground.grip.value_or(std::numeric_limits<double>::infinity()),
      vehicle_of(simulation).wheel_speed(),
      axle_contact_columns(vehicle_of(simulation)),
      speed_setpoint_column(simulation),
      ground.turn_response,
      estimate_columns(simulation.last_estimate()),
      qp_check_columns(diagnostics));
  }

  // The planner's verdict on a route, as a phrase.
  auto describe_route(const std::optional<Impasse>& impasse) -> std::string
  {
    if (not impasse) { return "traversable"; }
    if (impasse->kind == ImpasseKind::lethal_ground) {
      return std::format("impassable, lethal ground on the traversability map at {:.1f} m", impasse->distance);
    }
    if (impasse->kind == ImpasseKind::keep_out) {
      return std::format("impassable, a keep-out zone at {:.1f} m", impasse->distance);
    }
    if (impasse->kind == ImpasseKind::keep_in) {
      return std::format("impassable, the edge of the keep-in zone at {:.1f} m", impasse->distance);
    }
    if (impasse->kind == ImpasseKind::turn) {
      return std::format("impassable, a turn of {:.2f} m radius: passes the waypoint at {:.1f} m by {:.2f} m",
        1.0 / std::abs(impasse->curvature),
        impasse->distance,
        impasse->miss);
    }
    const char* kind = impasse->kind == ImpasseKind::climb     ? "climb"
                       : impasse->kind == ImpasseKind::descent ? "descent"
                                                               : "side slope";
    return std::format("impassable, a {} of {:.1f}% at {:.1f} m", kind, 100.0 * std::abs(impasse->grade), impasse->distance);
  }

  // Whether the planner judges the course traversable on the ground that it knows and on its traversability map. If
  // not, where and why. With the map: the route cost. Returns the verdict.
  auto report_route(std::ostream& out, const Course& course, const std::optional<PlannerMap>& map) -> bool
  {
    const auto verdict = map.transform([&](const PlannerMap& built) { return built.judge(course.path()); });
    const auto impasse = first_impasse(find_impasse(course.path(), course.profile()), verdict);
    out << "route: " << describe_route(impasse) << "\n";
    if (verdict) {
      out << std::format("route cost: mean {:.0f}, highest {:.0f} of {} (lethal)\n",
        verdict->cost.mean,
        verdict->cost.highest,
        static_cast<int>(costmap::lethal));
    }
    return not impasse;
  }

  // What the drive showed of an impasse, and the planner's verdict on the rest of the route from there. It is a report
  // only: it does not change pass or fail.
  void report_impasse_evidence(std::ostream& out, const std::vector<RouteVerdict>& verdicts)
  {
    if (verdicts.empty()) {
      out << "impasse evidence: none\n";
      return;
    }
    for (const auto& verdict : verdicts) {
      const auto& item = verdict.request.report.evidence;
      const char* kind = item.kind == ImpasseEvidenceKind::stall       ? "stall"
                         : item.kind == ImpasseEvidenceKind::slide_off ? "slide off"
                                                                        : "held by the plan";
      const std::string grip = item.learned_grip ? std::format("{:.2f} m/s²", *item.learned_grip) : "not learned";
      const std::string route =
        verdict.judged() ? describe_route(verdict.impasse) : "not judged, " + verdict.error;
      out << std::format(
        "impasse evidence: {} at {:.2f} s, {:.1f} m along the path, {:.2f} m off it, grade {:.1f}%, learned grip {}, "
        "felt resistance {:.2f} m/s²\n"
        "  route ahead on the ground that the vehicle learned: {}\n",
        kind,
        item.time,
        item.traveled,
        item.cross_track,
        100.0 * item.grade,
        grip,
        item.learned_resistance,
        route);
    }
  }

  auto describe_block(ImpasseKind kind) -> const char*
  {
    if (kind == ImpasseKind::keep_out) { return "a keep-out zone"; }
    if (kind == ImpasseKind::keep_in) { return "the edge of the keep-in zone"; }
    return "lethal ground";
  }

  // A vehicle in a keep-out zone or outside the keep-in zones at the end of the run.
  template<typename Simulation> void report_zone_breach(std::ostream& out, const Simulation& simulation)
  {
    const auto& breach = simulation.guidance().status().zone_breach;
    if (not breach) { return; }
    out << "zone breach: "
              << (*breach == costmap::ZoneKind::keep_out ? "in a keep-out zone" : "outside the keep-in zone") << "\n";
  }

  // Lethal ground or a zone that blocks the vehicle at the end of the run: where the outline first meets it, along the
  // path or ahead on the commanded heading, and whether the vehicle is at rest short of it.
  template<typename Simulation> void report_blocked(std::ostream& out, const Simulation& simulation)
  {
    const auto& status = simulation.guidance().status();
    if (not status.blocked) { return; }
    out << std::format("blocked: {} short of {} at {:.1f} m {}\n",
      status.held_short ? "held" : "stopping",
      describe_block(status.blocked->kind),
      status.blocked->distance,
      simulation.mission() ? "along the path" : "ahead on the heading");
  }

  auto describe_cause(control::EmergencyStopCause cause) -> std::string_view
  {
    switch (cause) {
    case control::EmergencyStopCause::operator_command: return "operator";
    case control::EmergencyStopCause::solver_failures: return "solves failed for the solver failure time";
    case control::EmergencyStopCause::state_lost: return "the estimate lost the speed or the heading";
    }
    return "";
  }

  // A latched emergency stop at the end of the run, with its cause.
  template<typename Simulation> void report_emergency_stop(std::ostream& out, const Simulation& simulation)
  {
    const auto& status = simulation.guidance().status();
    if (not status.emergency_stopped) { return; }
    out << "emergency stop: latched, " << describe_cause(*status.emergency_stop_cause) << "\n";
  }

  // A vehicle that rolled over, which ended the run.
  template<typename Simulation> void report_rollover(std::ostream& out, const Simulation& simulation)
  {
    if (not rolled_over(simulation)) { return; }
    const auto& state = vehicle_of(simulation).state();
    out << std::format("rolled over at {:.1f} s, at ({:.1f}, {:.1f}) m\n", simulation.time(), state.x, state.y);
  }

  template<typename Simulation> void report_lost_position(std::ostream& out, const Simulation& simulation)
  {
    const auto* hold = std::get_if<control::Holding>(&simulation.guidance().status().motion);
    if (not hold or hold->cause != control::StopCause::position_lost) { return; }
    out << "position lost: held until it is back\n";
  }

  // A suggested waypoint is not scored: its result shows only how close the vehicle came.
  auto waypoint_result(const WaypointRecord& record) -> const char*
  {
    if (record.kind != control::WaypointKind::required) { return record.within_tolerance ? "near" : "wide"; }
    return record.within_tolerance ? "ok" : "MISSED";
  }

  template<typename Simulation>
  auto report_mission(std::ostream& out, const Simulation& simulation, const Supervisor& supervisor) -> bool
  {
    const auto& mission = *simulation.mission();
    out << std::format("\n{:>4} {:>8} {:>4} {:>12} {:>8}\n", "wp", "time[s]", "lap", "closest[m]", "result");
    for (const auto& record : mission.history()) {
      out << std::format("{:>4} {:>8.2f} {:>4} {:>12.3f} {:>8}\n",
        record.index,
        record.time,
        record.lap,
        record.closest_approach,
        waypoint_result(record));
    }
    const bool all_achieved = control::mission_passed(mission.history());
    const bool finished = mission.course().path().is_closed() ? mission.laps() >= 1 : mission.completed();
    out << std::format("\nwaypoints passed: {}, laps: {}, completed: {}\n",
      mission.history().size(),
      mission.laps(),
      mission.completed() ? "yes" : "no");
    report_impasse_evidence(out, supervisor.verdicts());
    return all_achieved and finished and not mission.history().empty();
  }

  // The time at which the vehicle first closed a lap of a closed course, when it did.
  template<typename Simulation> auto first_lap_time(const Simulation& simulation) -> std::optional<double>
  {
    if (not simulation.mission()) { return std::nullopt; }
    for (const auto& record : simulation.mission()->history()) {
      if (record.lap == 1) { return record.time; }
    }
    return std::nullopt;
  }

  // The waypoints of the next lap that a closed-course run passes after its laps: the start, which closes the lap, and
  // one more, which shows that the vehicle holds the path past the seam.
  constexpr std::ptrdiff_t closing_waypoints = 2;

  // True when a closed course has run its laps and the first waypoints of the next lap.
  template<typename Simulation> auto laps_done(const Simulation& simulation, int laps) -> bool
  {
    const auto& mission = simulation.mission();
    if (laps <= 0 or not mission or not mission->course().path().is_closed()) { return false; }
    return std::ranges::count_if(mission->history(), [&](const WaypointRecord& record) { return record.lap >= laps; })
           >= closing_waypoints;
  }

  // The configuration layers as one CSV cell: separated by spaces, with no commas.
  auto config_cell(const std::vector<std::string>& layers) -> std::string
  {
    std::string cell;
    for (const auto& layer : layers) { cell += (cell.empty() ? "" : " ") + layer; }
    std::ranges::replace(cell, ',', ';');
    return cell;
  }

  auto name_of_run(const HeadlessOptions& options) -> std::string
  {
    if (options.mission_path) { return *options.mission_path; }
    if (options.heading_deg) { return "heading"; }
    return options.waypoints_path ? *options.waypoints_path : options.scenario;
  }

  // What the check found in the solutions of this run. Empty when the check is off.
  template<typename Simulation> auto checked_solutions(const Simulation& simulation) -> std::optional<control::QpCheckTally>
  {
    const auto& controller = simulation.controller();
    if (not controller.config().qp_check.enabled) { return std::nullopt; }
    return controller.qp_check_tally();
  }

  void report_qp_check(std::ostream& out, const std::optional<control::QpCheckTally>& tally)
  {
    if (not tally) { return; }
    out << std::format(
      "QP check: {} of {} solutions rejected, at most {} in a row; of the solved ones, the largest move is {:.2e}, the "
      "largest distance {:.2e}\n",
      tally->rejected(),
      tally->checked(),
      tally->longest_rejected_run(),
      tally->largest_move(),
      tally->largest_distance());
  }

  template<typename Simulation>
  auto result_of(const Simulation& simulation,
    const AppSettings& settings,
    const HeadlessOptions& options,
    const RunStatistics& statistics,
    bool passed) -> HeadlessResult
  {
    const double samples = std::max(1, statistics.control_samples);
    return { .vehicle = vehicle_label(settings),
      .scenario = name_of_run(options),
      .passed = passed,
      .route_traversable = {},
      .simulated_time = simulation.time(),
      .max_lateral = statistics.max_lateral,
      .rms_lateral = std::sqrt(statistics.sum_squared_lateral / samples),
      .max_speed_error = statistics.max_speed_error,
      .waypoints_passed = simulation.mission() ? simulation.mission()->history().size() : std::size_t{ 0 },
      .first_lap = first_lap_time(simulation),
      .solver_failures = statistics.solver_failures,
      .qp_check = checked_solutions(simulation),
      .emergency_stopped = simulation.guidance().status().emergency_stopped,
      .rolled_over = rolled_over(simulation) };
  }

  void write_summary(const std::string& path,
    const HeadlessResult& result,
    const AppSettings& settings,
    const HeadlessOptions& options)
  {
    std::ofstream file{ path };
    if (not file) { throw std::invalid_argument("cannot write summary file " + path); }
    file << "vehicle,scenario,terrain,surface,control_rate_hz,sensing_delay_ms,actuation_delay_ms,result,max_lateral_m,rms_lateral_m,"
            "max_speed_error_mps,waypoints_passed,first_lap_s,config\n";
    file << std::format("{},{},{},{},{:.1f},{:.1f},{:.1f},{},{:.3f},{:.3f},{:.3f},{},{},{}\n",
      result.vehicle,
      result.scenario,
      settings.terrain,
      settings.surface,
      1.0 / settings.simulation.control_period,
      1000.0 * settings.simulation.sensing_delay,
      1000.0 * settings.simulation.actuation_delay,
      result.passed ? "PASS" : "FAIL",
      result.max_lateral,
      result.rms_lateral,
      result.max_speed_error,
      result.waypoints_passed,
      result.first_lap ? std::format("{:.2f}", *result.first_lap) : std::string{},
      config_cell(options.config_layers));
  }

  template<typename Simulation>
  auto report_heading(std::ostream& out, const Simulation& simulation, const HeadlessCriteria& criteria) -> bool
  {
    const auto& errors = simulation.errors();
    out << std::format("\nfinal heading error: {:.2f} deg, final speed error: {:.3f} m/s\n",
      errors.heading * radians_to_degrees,
      errors.speed);
    return std::abs(errors.heading) < criteria.heading_tolerance and std::abs(errors.speed) < criteria.speed_tolerance;
  }

  // Watches the true ground under base_link for a place that the vehicle cannot pass, whatever its maps say.
  class LethalGroundWatch
  {
  public:
    LethalGroundWatch(const AppSettings& settings, control::SpeedProfileParams vehicle)
      : terrain_{ active_terrain(settings) }, surface_{ active_surface(settings) }, vehicle_{ std::move(vehicle) },
        params_{ settings.costmap.planner.ground }
    {}

    void observe(const VehicleState& vehicle)
    {
      if (crossed_ or not vehicle_.ground) { return; }
      const auto gradient = terrain_.gradient(vehicle.x, vehicle.y);
      const auto surface = surface_.at(vehicle.x, vehicle.y);
      const costmap::GroundEstimate ground{ .grade_east = { .value = gradient.east, .confidence = 1.0 },
        .grade_north = { .value = gradient.north, .confidence = 1.0 },
        .grip = { .value = surface.grip, .confidence = 1.0 },
        .drag = { .value = surface.drag, .confidence = 1.0 } };
      if (control::assess_ground(vehicle_, ground, params_).lethal) { crossed_ = { .x = vehicle.x, .y = vehicle.y }; }
    }
    // The first place that the vehicle drove over and cannot pass.
    [[nodiscard]] auto crossed() const -> const std::optional<costmap::Point>& { return crossed_; }

  private:
    Terrain terrain_;
    SurfaceField surface_;
    control::SpeedProfileParams vehicle_;
    control::GroundCostParams params_;
    std::optional<costmap::Point> crossed_;
  };

  // Reads a waypoint file in the /api/waypoints JSON format and prints the points in both frames.
  auto load_waypoint_file(std::ostream& out, const std::string& path, const GeodeticPosition& default_datum)
    -> std::optional<Scenario>
  {
    std::ifstream file{ path };
    if (not file) { throw std::invalid_argument("cannot open waypoint file " + path); }
    const auto request = parse_waypoint_request(nlohmann::json::parse(file));
    if (not request) { throw std::invalid_argument(request.error()); }
    const auto map_frame = map_of_route(*request, MapFrame{ default_datum });
    const auto points = resolve_waypoints(*request, map_frame);

    const auto& datum = map_frame.origin();
    out << std::format("datum: {:.7f}, {:.7f}\n", datum.latitude_deg, datum.longitude_deg);
    for (std::size_t index = 0; index < points.size(); ++index) {
      const auto& point = points[index];
      const auto geodetic = map_frame.to_geodetic(point);
      out << std::format("  wp {:2}: {:12.7f}, {:12.7f}  ->  east {:9.2f} m, north {:9.2f} m\n",
        index,
        geodetic.latitude_deg,
        geodetic.longitude_deg,
        point.x,
        point.y);
    }
    const char* frame = request->frame == WaypointFrame::wgs84 ? "lat/lon" : "map x/y";
    return Scenario{ .name = path,
      .description = std::format("{} waypoints from file, {}", frame, is_closed(request->closure) ? "closed" : "open"),
      .waypoints = points,
      .closure = request->closure,
      .most_offset = request->most_offset };
  }

  template<typename Simulation> void report_timing(std::ostream& out, const Simulation& simulation)
  {
    out << std::format(
      "timing: control {:.1f} Hz, physics step {:.3f} ms, sensing delay {:.1f} ms, actuation delay {:.1f} ms\n",
      1.0 / simulation.config().control_period,
      1000.0 * simulation.physics_dt(),
      1000.0 * simulation.config().sensing_delay,
      1000.0 * simulation.config().actuation_delay);
  }

  void report_statistics(std::ostream& out, const RunStatistics& statistics, double budget_ms)
  {
  const double samples = std::max(1, statistics.control_samples);
  out << std::format("lateral error: max {:.3f} m, rms {:.3f} m\n",
    statistics.max_lateral,
    std::sqrt(statistics.sum_squared_lateral / samples));
  out << std::format("max speed error {:.3f} m/s, steepest grade {:.1f}%\n",
    statistics.max_speed_error,
    100.0 * statistics.max_abs_grade);
  if (statistics.most_left_shift > 0.0 or statistics.most_right_shift > 0.0) {
    out << std::format("beside the route on cheaper ground: up to {:.1f} m to the left, {:.1f} m to the right\n",
      statistics.most_left_shift,
      statistics.most_right_shift);
  }
  if (statistics.max_position_deviation) {
    out << std::format(
      "position estimate: error at most {:.3f} m, deviation at most {:.3f} m, dead reckoning {:.0f}% of the run, "
      "fixes rejected {}, position resets {}\n",
      statistics.max_position_error,
      *statistics.max_position_deviation,
      100.0 * statistics.dead_reckoning_samples / samples,
      statistics.rejected_fixes,
      statistics.position_resets);
  }
  if (statistics.gate_stopped_at) {
    out << std::format("warning: the command gate stopped the vehicle at {:.1f} s: a command was not valid or too old\n",
      *statistics.gate_stopped_at);
  }
  if (statistics.backup_since) {
    out << std::format("warning: the navigation filter failed at {:.1f} s: the vehicle drove on slower, on the "
                             "estimate of the autopilot's filter\n",
      *statistics.backup_since);
  }
  out << std::format("QP solve time: mean {:.3f} ms, max {:.3f} ms, failures {}\n",
    statistics.sum_solve_ms / samples,
    statistics.max_solve_ms,
    statistics.solver_failures);
  out << std::format(
    "controller CPU time (mean/max ms): assembly {:.3f}/{:.3f}, solve {:.3f}/{:.3f}, check {:.3f}/{:.3f}; "
    "compute WCET {:.3f} ms, deadline misses {}/{} over {:.2f} ms budget\n",
    statistics.sum_assembly_ms / samples,
    statistics.max_assembly_ms,
    statistics.sum_solve_ms / samples,
    statistics.max_solve_ms,
    statistics.sum_check_ms / samples,
    statistics.max_check_ms,
    statistics.max_compute_ms,
    statistics.deadline_misses,
    statistics.control_samples,
    budget_ms);
  if (statistics.max_estimator_ms) {
    out << std::format("state estimator CPU time (mean/max ms): {:.4f}/{:.4f}, in the compute WCET\n",
      statistics.sum_estimator_ms / samples,
      *statistics.max_estimator_ms);
  }
  if (statistics.max_link_ms) {
    out << std::format("MAVLink CPU time (mean/max ms): parse and encode {:.4f}/{:.4f}, in the compute WCET\n",
      statistics.sum_link_ms / samples,
      *statistics.max_link_ms);
  }
  }

  template<typename Simulation>
  auto run_scenario(Simulation& simulation, const AppSettings& settings, const HeadlessOptions& options, std::ostream& out)
    -> HeadlessResult
  {
    report_timing(out, simulation);
    // It only judges the impasse reports: a run without a mission has no replans.
    Supervisor supervisor{ true };
    std::optional<bool> traversable;
    if (options.heading_deg) {
      const double speed = options.speed.value_or(setup_for<Simulation>(settings).speed_profile.cruise_speed);
      simulation.command_heading_speed({ .heading = *options.heading_deg / radians_to_degrees, .speed = speed });
      out << std::format("heading/speed command: {:.1f} deg at {:.1f} m/s\n", *options.heading_deg, speed);
      supervisor.set_map(PlannerMap::build(planner_world(settings)));
    } else {
      std::optional<Scenario> scenario;
      if (options.waypoints_path) {
        scenario = load_waypoint_file(out, *options.waypoints_path, settings.datum);
      } else if (const auto* named = find_scenario(settings.scenarios, options.scenario)) {
        scenario = *named;
      }
      if (not scenario) {
        std::string message = "unknown scenario '" + options.scenario + "'. available:";
        for (const auto& known : settings.scenarios) { message += ' ' + known.name; }
        throw std::invalid_argument(message);
      }
      simulation.reset(start_pose(*scenario));
      control::Course route{ scenario->waypoints, scenario->closure, simulation.speed_profile() };
      route.set_most_offset(scenario->most_offset);
      simulation.follow_course(std::move(route));
      out << std::format("scenario: {} ({})\n", scenario->name, scenario->description);
      const auto& course = simulation.mission()->course();
      auto map = PlannerMap::build(planner_world(settings));
      if (map) {
        const auto start = scenario->waypoints.front();
        const auto legs = planning::legs_of(course.path(), { .x = start.x, .y = start.y });
        if (auto wider = map->widened_for(legs)) { map = std::move(wider); }
      }
      traversable = report_route(out, course, map);
      supervisor.set_map(std::move(map));
    }

    auto csv = open_csv(options);

    RunStatistics statistics;
    LethalGroundWatch lethal_ground{ settings, simulation.speed_profile() };
    const auto control_steps = simulation.control_interval_steps();
    const double budget_ms = simulation.controller().config().real_time_budget_ms;
    std::int64_t step = 0;
    while (simulation.time() < options.duration) {
      simulation.step();
      if (step++ % control_steps == 0) {
        statistics.record(simulation, budget_ms);
        if (options.heading_deg) { lethal_ground.observe(vehicle_of(simulation).state()); }
        if (csv.is_open()) { write_csv_row(csv, simulation); }
        // No planner takes the ground readings of a run without a mission.
        (void)simulation.take_ground_readings();
        supervisor.send_ground(simulation);
      }
      if (rolled_over(simulation)) { break; }
      supervisor.judge_reports(simulation);
      if (simulation.mission() and simulation.mission()->completed()
          and std::abs(vehicle_of(simulation).state().speed) < 0.05) {
        break;
      }
      if (laps_done(simulation, options.laps)) { break; }
    }

    const bool reached =
      simulation.mission() ? report_mission(out, simulation, supervisor) : report_heading(out, simulation, settings.headless);
    const bool success = reached and not lethal_ground.crossed() and not rolled_over(simulation);
    report_rollover(out, simulation);
    if (const auto& place = lethal_ground.crossed()) {
      out << std::format("drove over lethal ground at ({:.1f}, {:.1f}) m\n", place->x, place->y);
    }
    report_emergency_stop(out, simulation);
    report_lost_position(out, simulation);
    report_blocked(out, simulation);
    report_zone_breach(out, simulation);
    report_statistics(out, statistics, budget_ms);
    report_qp_check(out, checked_solutions(simulation));
    out << std::format("simulated {:.1f} s -> {}\n", simulation.time(), success ? "PASS" : "FAIL");
    auto result = result_of(simulation, settings, options, statistics, success);
    result.route_traversable = traversable;
    return result;
  }
  auto load_mission_file(const std::string& path) -> std::vector<MissionStep>
  {
    std::ifstream file{ path };
    if (not file) { throw std::invalid_argument("cannot open mission file " + path); }
    auto steps = parse_operator_mission(nlohmann::json::parse(file));
    if (not steps) { throw std::invalid_argument(path + ": " + steps.error()); }
    return std::move(*steps);
  }

  // The map of a mission: that of its first route.
  auto mission_map(const std::vector<MissionStep>& steps, const GeodeticPosition& default_datum) -> MapFrame
  {
    const MapFrame default_map{ default_datum };
    for (const auto& step : steps) {
      if (const auto* route = std::get_if<RouteStep>(&step)) { return map_of_route(route->request, default_map); }
    }
    return default_map;
  }

  // The vehicle starts at the first waypoint of the first route, toward its second waypoint. With no route, at the
  // origin of the map.
  auto mission_start_pose(const std::vector<MissionStep>& steps, const MapFrame& map_frame) -> VehicleState
  {
    for (const auto& step : steps) {
      const auto* route = std::get_if<RouteStep>(&step);
      if (route == nullptr) { continue; }
      return start_pose(Scenario{
        .name = {}, .description = {}, .waypoints = resolve_waypoints(route->request, map_frame), .closure = route->request.closure });
    }
    return {};
  }

  void report_steps(std::ostream& out, const OperatorMissionRunner& runner)
  {
    out << "\nsteps:\n";
    std::size_t number = 0;
    for (const auto& outcome : runner.outcomes()) {
      const std::string span = outcome.ended > outcome.started + 1e-9
                                 ? std::format("{:7.2f}-{:7.2f} s", outcome.started, outcome.ended)
                                 : std::format("{:7.2f} s{:9}", outcome.started, "");
      out << std::format("  {:>2} {} {:<28} {}{}\n",
        ++number,
        span,
        outcome.description,
        outcome.met ? "ok" : "NOT MET",
        outcome.note.empty() ? "" : " (" + outcome.note + ")");
    }
  }

  // The waypoints of every route, scored from the true state. True when every required one is within tolerance.
  template<typename Simulation> auto report_routes(std::ostream& out, const Simulation& simulation) -> bool
  {
    const auto& score = simulation.score_log();
    out << std::format("\n{:>5} {:>4} {:>8} {:>4} {:>12} {:>8}\n", "route", "wp", "time[s]", "lap", "closest[m]", "result");
    std::vector<WaypointRecord> records;
    for (const auto& entry : score) {
      const auto& record = entry.record;
      records.push_back(record);
      out << std::format("{:>5} {:>4} {:>8.2f} {:>4} {:>12.3f} {:>8}\n",
        entry.route,
        entry.index,
        record.time,
        record.lap,
        record.closest_approach,
        waypoint_result(record));
    }
    out << std::format("\nwaypoints passed: {} on {} routes\n", score.size(), simulation.guidance().status().route);
    return not records.empty() and control::mission_passed(records);
  }

  template<typename Simulation>
  auto run_mission(Simulation& simulation, const AppSettings& settings, const HeadlessOptions& options, std::ostream& out)
    -> HeadlessResult
  {
    report_timing(out, simulation);
    auto steps = load_mission_file(*options.mission_path);
    const auto map_frame = mission_map(steps, settings.datum);
    out << std::format("mission: {} ({} steps)\n", *options.mission_path, steps.size());
    simulation.reset(mission_start_pose(steps, map_frame));
    simulation.set_gear(control::Gear::park);
    OperatorMissionRunner runner{ std::move(steps), map_frame };
    runner.set_world(settings);

    auto csv = open_csv(options);
    RunStatistics statistics;
    const auto control_steps = simulation.control_interval_steps();
    const double budget_ms = simulation.controller().config().real_time_budget_ms;
    std::int64_t step = 0;
    while (simulation.time() < options.duration) {
      runner.advance(simulation);
      if (runner.finished()) { break; }
      simulation.step();
      if (step++ % control_steps == 0) {
        statistics.record(simulation, budget_ms);
        if (csv.is_open()) { write_csv_row(csv, simulation); }
      }
      if (rolled_over(simulation)) { break; }
    }
    runner.stop(simulation.time());

    report_steps(out, runner);
    const bool routes_passed = report_routes(out, simulation);
    runner.judge_reports(simulation);
    report_rollover(out, simulation);
    report_impasse_evidence(out, runner.supervisor().verdicts());
    report_emergency_stop(out, simulation);
    report_lost_position(out, simulation);
    report_blocked(out, simulation);
    report_zone_breach(out, simulation);
    if (runner.supervisor().replans() > 0) {
      out << std::format("replans after a block or a hold: {}\n", runner.supervisor().replans());
    }
    report_learned_ground(out, runner.supervisor());
    report_statistics(out, statistics, budget_ms);
    report_qp_check(out, checked_solutions(simulation));
    const bool success = runner.passed() and routes_passed and not rolled_over(simulation);
    out << std::format("simulated {:.1f} s -> {}\n", simulation.time(), success ? "PASS" : "FAIL");
    return result_of(simulation, settings, options, statistics, success);
  }
}// namespace

auto run_headless(const AppSettings& settings, const HeadlessOptions& options, std::ostream& out) -> HeadlessResult
{
  out << "vehicle: " << vehicle_label(settings) << ", terrain: " << settings.terrain << ", surface: " << settings.surface
      << (settings.terrain_aware_prediction ? "" : " (controller predicts flat ground)") << '\n';
  auto simulation = make_simulation(settings, {});
  const auto result = std::visit(
    [&](auto& active) {
      return options.mission_path ? run_mission(active, settings, options, out)
                                  : run_scenario(active, settings, options, out);
    },
    simulation);
  if (options.summary_path) { write_summary(*options.summary_path, result, settings, options); }
  return result;
}

}// namespace app
