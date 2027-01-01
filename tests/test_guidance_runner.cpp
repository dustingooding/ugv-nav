#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include "control/guidance_runner.hpp"

using Catch::Approx;

namespace {
constexpr int steps = 10;
constexpr double dt = 0.1;
}// namespace

TEST_CASE("A heading command gives a heading reference that starts at the measured position", "[guidance]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  const double heading = std::numbers::pi / 2.0;
  runner.command_heading_speed({ .heading = heading, .speed = 3.0 });

  const auto reference =
    runner.update(
      { .estimate = control::exact_estimate({ .x = 5.0, .y = -2.0, .yaw = 0.3, .speed = 1.0 }, 0.0) }, steps, dt);

  REQUIRE(reference.tracking == control::TrackingMode::heading_speed);
  REQUIRE(reference.points.size() == steps + 1);
  CHECK(reference.points.front().x == Approx(5.0));
  CHECK(reference.points.front().y == Approx(-2.0));
  CHECK(reference.points.back().y == Approx(-2.0 + 3.0 * dt * steps));
  CHECK(reference.points.back().yaw == Approx(heading));
  CHECK(runner.status().mode == control::GuidanceMode::heading_speed);
}

namespace {
// A straight open route along the x axis of `map`, with rejoining turns of 3 m.
auto follow_straight_route(control::GuidanceRunner& runner) -> void
{
  runner.follow_waypoints({ { 0.0, 0.0 }, { 100.0, 0.0 } },
    control::PathClosure::open,
    control::SpeedProfileParams{ .cruise_speed = 8.0, .turning_radius = 3.0 });
}

auto at(double x, double y, double yaw, double speed = 0.0) -> control::GuidanceObservation
{
  return { .estimate = control::exact_estimate({ .x = x, .y = y, .yaw = yaw, .speed = speed }, 0.0) };
}
}// namespace

TEST_CASE("On the path, the waypoint reference starts at the projection of the measured position", "[guidance]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);

  const auto reference = runner.update(at(10.0, 0.5, 0.0), steps, dt);

  REQUIRE(reference.tracking == control::TrackingMode::position);
  CHECK(reference.points.front().x == Approx(10.0).margin(0.05));
  CHECK(reference.points.front().y == Approx(0.0).margin(0.05));
  CHECK(runner.status().mode == control::GuidanceMode::waypoints);
}

TEST_CASE("Off the path and facing away, the waypoint reference rejoins from the measured pose", "[guidance]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);

  const auto reference = runner.update(at(10.0, 3.0, std::numbers::pi / 2.0), steps, dt);

  CHECK(reference.points.front().x == Approx(10.0).margin(0.05));
  CHECK(reference.points.front().y == Approx(3.0).margin(0.05));
}

TEST_CASE("On the path and facing against its direction, the waypoint reference rejoins from the measured pose",
  "[guidance]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);

  const auto reference = runner.update(at(10.0, 0.0, std::numbers::pi), steps, dt);

  CHECK(reference.points.front().x == Approx(10.0).margin(0.05));
  CHECK(std::cos(reference.points.front().yaw) < -0.9);
}

TEST_CASE("A wider cross-track deadband keeps a vehicle that faces away on the path reference", "[guidance]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .cross_track_deadband = 2.0 } };
  follow_straight_route(runner);

  const auto reference = runner.update(at(10.0, 1.5, std::numbers::pi / 2.0), steps, dt);

  CHECK(reference.points.front().y == Approx(0.0).margin(0.05));
}

TEST_CASE("Past the recovery distance, the waypoint reference holds the speed floor of the profile", "[guidance]")
{
  const control::GuidanceParams params{
    .cross_track_deadband = 1.0, .recovery_distance = 4.0, .recovery_speed_floor = 0.15
  };
  control::GuidanceRunner far_runner{ params };
  control::GuidanceRunner near_runner{ params };
  follow_straight_route(far_runner);
  follow_straight_route(near_runner);
  constexpr int long_steps = 50;

  const auto far = far_runner.update(at(10.0, 6.0, 0.0), long_steps, dt);
  const auto near = near_runner.update(at(10.0, 0.0, 0.0), long_steps, dt);

  CHECK(far.points.back().speed == Approx(0.15 * 8.0).margin(0.01));
  CHECK(near.points.back().speed > 2.0 * far.points.back().speed);
}

TEST_CASE("Progress and lateral error follow the measured position", "[guidance]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);

  (void)runner.update(at(10.0, 0.0, 0.0), steps, dt);
  (void)runner.update(at(12.0, 0.4, 0.0), steps, dt);

  CHECK(runner.status().progress == Approx(12.0).margin(0.05));
  CHECK(runner.status().traveled == Approx(12.0).margin(0.05));
  CHECK(runner.status().lateral_error == Approx(0.4).margin(0.01));
}

TEST_CASE("Progress moves at most the projection window per update", "[guidance]")
{
  control::GuidanceRunner narrow{ control::GuidanceParams{ .projection_window = 5.0 } };
  control::GuidanceRunner wide{ control::GuidanceParams{ .projection_window = 50.0 } };
  follow_straight_route(narrow);
  follow_straight_route(wide);

  for (auto* runner : { &narrow, &wide }) {
    (void)runner->update(at(10.0, 0.0, 0.0), steps, dt);
    (void)runner->update(at(30.0, 0.0, 0.0), steps, dt);
  }

  CHECK(narrow.status().progress == Approx(15.0).margin(0.2));
  CHECK(wide.status().progress == Approx(30.0).margin(0.05));
}

namespace {
// Holds the vehicle at rest 10 m along the route for `duration` [s], at the control rate, with `learned` ground.
void hold_still(control::GuidanceRunner& runner, double duration, const control::GroundEstimate& ground = {})
{
  for (double time = 0.0; time <= duration; time += dt) {
    const control::GuidanceObservation observation{
      .estimate = control::exact_estimate({ .x = 10.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 }, time), .ground = ground
    };
    (void)runner.update(observation, steps, dt);
  }
}
}// namespace

TEST_CASE("A vehicle that stays at rest while its route asks it to move gives one stall report", "[guidance][impasse]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .impasse = { .stall_time = 5.0 } } };
  follow_straight_route(runner);

  hold_still(runner, 6.0);

  REQUIRE(runner.status().impasse_reports.size() == 1);
  const auto& report = runner.status().impasse_reports.front();
  CHECK(report.evidence.kind == control::ImpasseEvidenceKind::stall);
  CHECK(report.evidence.traveled == Approx(10.0).margin(0.05));
}

TEST_CASE("A stall report carries the evidence and the place on the route, and no block when the course is clear",
  "[guidance][impasse]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .impasse = { .stall_time = 5.0 } } };
  follow_straight_route(runner);

  hold_still(runner, 6.0, { .grip = 1.0, .resistance = 0.4 });

  REQUIRE(runner.status().impasse_reports.size() == 1);
  const auto& report = runner.status().impasse_reports.front();
  CHECK(report.evidence.learned_grip == 1.0);
  CHECK(report.evidence.learned_resistance == Approx(0.4));
  CHECK(report.progress == Approx(10.0).margin(0.05));
  CHECK_FALSE(report.blocked.has_value());
}

namespace {
// Gives the runner one observation every control step from `start` [s] to `end` [s], at `position` and `speed`.
void observe_over(control::GuidanceRunner& runner, double start, double end, double x, double y, double speed)
{
  for (double time = start; time <= end + 1e-9; time += dt) {
    (void)runner.update(
      { .estimate = control::exact_estimate({ .x = x, .y = y, .yaw = 0.0, .speed = speed }, time) }, steps, dt);
  }
}
}// namespace

TEST_CASE("A vehicle that passes the end of an open route at speed reaches the path end and does not arrive",
  "[guidance][arrival]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);

  for (double x = 90.0; x <= 100.0; x += 0.5) { observe_over(runner, x, x, x, 0.0, 5.0); }

  CHECK(runner.status().path_end_reached);
  CHECK_FALSE(runner.status().arrived);
}

TEST_CASE("A vehicle that stops outside the waypoint tolerance of the end does not arrive", "[guidance][arrival]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .waypoint_tolerance = 1.0, .arrival_dwell = 1.0 } };
  follow_straight_route(runner);

  observe_over(runner, 0.0, 3.0, 100.0, 2.0, 0.0);

  CHECK_FALSE(runner.status().arrived);
}

TEST_CASE("A vehicle that stays stopped within the tolerance of the end for the dwell arrives", "[guidance][arrival]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .waypoint_tolerance = 1.0, .arrival_dwell = 1.0 } };
  follow_straight_route(runner);

  observe_over(runner, 0.0, 0.8, 99.5, 0.3, 0.0);
  CHECK_FALSE(runner.status().arrived);

  observe_over(runner, 0.9, 1.2, 99.5, 0.3, 0.0);
  CHECK(runner.status().arrived);
}

TEST_CASE("A vehicle that moves again before the dwell ends starts the dwell again", "[guidance][arrival]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .arrival_dwell = 1.0 } };
  follow_straight_route(runner);

  observe_over(runner, 0.0, 0.8, 99.5, 0.0, 0.0);
  observe_over(runner, 0.9, 0.9, 99.5, 0.0, 0.5);
  observe_over(runner, 1.0, 1.5, 99.5, 0.0, 0.0);

  CHECK_FALSE(runner.status().arrived);
}

TEST_CASE("A vehicle that the plan holds at rest in the middle of its route gives one held report",
  "[guidance][impasse]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .impasse = { .stall_time = 5.0 } } };
  // A 30% climb that the drive cannot make: the plan holds the vehicle at its foot.
  runner.follow_waypoints({ { 0.0, 0.0 }, { 100.0, 0.0 } },
    control::PathClosure::open,
    { .cruise_speed = 8.0,
      .ground = control::GroundCapability{ .terrain = control::Terrain{ .grade_east = 0.3 },
        .body = { .rolling_resistance = 0.0, .drag_area = 0.0 },
        .limits = { .max_acceleration = 1.0, .max_deceleration = 6.0, .max_speed = 20.0 } } });

  observe_over(runner, 0.0, 6.0, 10.0, 0.0, 0.0);

  REQUIRE(runner.status().impasse_reports.size() == 1);
  CHECK(runner.status().impasse_reports.front().evidence.kind == control::ImpasseEvidenceKind::held);
}

TEST_CASE("A vehicle that stays stopped at the end of its open route gives no impasse report", "[guidance][impasse]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .impasse = { .stall_time = 5.0 } } };
  follow_straight_route(runner);

  observe_over(runner, 0.0, 10.0, 99.8, 0.0, 0.0);

  CHECK(runner.status().impasse_reports.empty());
}

TEST_CASE("The guidance starts in Drive and not parked", "[guidance][gear]")
{
  const control::GuidanceRunner runner{ control::GuidanceParams{} };

  CHECK(runner.status().gear == control::Gear::drive);
  CHECK_FALSE(runner.status().parked);
}

namespace {
// The largest drop of speed from one reference point to the next, as a deceleration [m/s²].
auto hardest_braking(const control::ReferenceTrajectory& reference) -> double
{
  double hardest = 0.0;
  for (std::size_t k = 0; k + 1 < reference.points.size(); ++k) {
    hardest = std::max(hardest, (reference.points[k].speed - reference.points[k + 1].speed) / dt);
  }
  return hardest;
}

auto at_time(double time, double x, double y, double yaw, double speed) -> control::GuidanceObservation
{
  return { .estimate = control::exact_estimate({ .x = x, .y = y, .yaw = yaw, .speed = speed }, time) };
}
}// namespace

TEST_CASE("In Park, a vehicle at rest on its route gets a zero-speed reference at its position", "[guidance][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  runner.set_gear(control::Gear::park);

  const auto reference = runner.update(at(10.0, 0.3, 0.1), steps, dt);

  CHECK(runner.status().gear == control::Gear::park);
  CHECK(reference.tracking == control::TrackingMode::hold);
  for (const auto& point : reference.points) {
    CHECK(point.speed == 0.0);
    CHECK(point.x == Approx(10.0));
    CHECK(point.y == Approx(0.3));
    CHECK(point.yaw == Approx(0.1));
  }
}

TEST_CASE("In Park, the hold keeps the heading at which the vehicle stopped", "[guidance][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  runner.set_gear(control::Gear::park);

  (void)runner.update(at_time(0.0, 10.0, 0.0, 0.1, 0.0), steps, dt);
  const auto reference = runner.update(at_time(0.1, 10.0, 0.0, 0.25, 0.0), steps, dt);

  for (const auto& point : reference.points) { CHECK(point.yaw == Approx(0.1)); }
}

TEST_CASE("Park while moving on a route slows within the comfort deceleration along the path", "[guidance][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  constexpr int long_steps = 50;
  const double comfort = control::SpeedProfileParams{}.max_deceleration;

  (void)runner.update(at(10.0, 0.0, 0.0, 6.0), long_steps, dt);
  runner.set_gear(control::Gear::park);
  const auto reference = runner.update(at(10.5, 0.0, 0.0, 6.0), long_steps, dt);

  REQUIRE(reference.tracking == control::TrackingMode::position);
  CHECK(reference.points.front().speed == Approx(6.0));
  CHECK(hardest_braking(reference) <= Approx(comfort).epsilon(0.01));
  CHECK(reference.points.back().speed == Approx(0.0));
  CHECK_FALSE(runner.status().parked);
}

TEST_CASE("A vehicle in Park that stays stopped for the dwell is parked", "[guidance][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .arrival_dwell = 1.0 } };
  follow_straight_route(runner);
  runner.set_gear(control::Gear::park);

  observe_over(runner, 0.0, 0.8, 10.0, 0.0, 0.0);
  CHECK_FALSE(runner.status().parked);

  observe_over(runner, 0.9, 1.2, 10.0, 0.0, 0.0);
  CHECK(runner.status().parked);
}

TEST_CASE("A vehicle in Park that still moves is not parked", "[guidance][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .arrival_dwell = 1.0 } };
  follow_straight_route(runner);
  runner.set_gear(control::Gear::park);

  observe_over(runner, 0.0, 2.0, 10.0, 0.0, 1.0);

  CHECK_FALSE(runner.status().parked);
}

TEST_CASE("Drive after Park resumes the route from the projection of the vehicle", "[guidance][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  runner.set_gear(control::Gear::park);
  observe_over(runner, 0.0, 2.0, 10.0, 0.4, 0.0);
  REQUIRE(runner.status().parked);

  runner.set_gear(control::Gear::drive);
  const auto reference = runner.update(at_time(2.1, 10.0, 0.4, 0.0, 0.0), steps, dt);

  CHECK(runner.status().gear == control::Gear::drive);
  CHECK_FALSE(runner.status().parked);
  REQUIRE(reference.tracking == control::TrackingMode::position);
  CHECK(reference.points.front().y == Approx(0.0).margin(0.05));
  CHECK(reference.points.front().speed == Approx(0.0));
  CHECK(reference.points.back().speed > 0.0);
}

TEST_CASE("A vehicle that its plan would hold gives no impasse report while it is in Park", "[guidance][gear][impasse]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .impasse = { .stall_time = 5.0 } } };
  // A 30% climb that the drive cannot make: in Drive, the plan holds the vehicle at its foot and it reports held.
  runner.follow_waypoints({ { 0.0, 0.0 }, { 100.0, 0.0 } },
    control::PathClosure::open,
    { .cruise_speed = 8.0,
      .ground = control::GroundCapability{ .terrain = control::Terrain{ .grade_east = 0.3 },
        .body = { .rolling_resistance = 0.0, .drag_area = 0.0 },
        .limits = { .max_acceleration = 1.0, .max_deceleration = 6.0, .max_speed = 20.0 } } });
  runner.set_gear(control::Gear::park);

  observe_over(runner, 0.0, 6.0, 10.0, 0.0, 0.0);

  CHECK(runner.status().impasse_reports.empty());
}

TEST_CASE("In Park, a heading command stops on its heading, and Drive resumes the command", "[guidance][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  const double heading = std::numbers::pi / 2.0;
  runner.command_heading_speed({ .heading = heading, .speed = 3.0 });
  constexpr int long_steps = 40;
  const double comfort = control::SpeedProfileParams{}.max_deceleration;

  runner.set_gear(control::Gear::park);
  const auto stopping = runner.update(at(0.0, 0.0, heading, 3.0), long_steps, dt);

  CHECK(stopping.tracking == control::TrackingMode::heading_speed);
  CHECK(hardest_braking(stopping) <= Approx(comfort).epsilon(0.01));
  CHECK(stopping.points.back().speed == Approx(0.0));
  for (const auto& point : stopping.points) { CHECK(point.yaw == Approx(heading)); }

  runner.set_gear(control::Gear::drive);
  const auto driving = runner.update(at(0.0, 2.0, heading, 0.0), long_steps, dt);

  CHECK(driving.points.back().speed == Approx(3.0));
}

TEST_CASE("Park while off the path and facing away from it stops on the vehicle's heading", "[guidance][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  const double away = std::numbers::pi / 2.0;
  runner.set_gear(control::Gear::park);

  const auto reference = runner.update(at(10.0, 3.0, away, 3.0), steps, dt);

  CHECK(reference.tracking == control::TrackingMode::heading_speed);
  CHECK(reference.points.front().y == Approx(3.0));
  for (const auto& point : reference.points) { CHECK(point.yaw == Approx(away)); }
}

namespace {
// A straight open route of three waypoints along the x axis: (0, 0), (50, 0), (100, 0).
void follow_three_waypoints(control::GuidanceRunner& runner)
{
  runner.follow_waypoints({ { 0.0, 0.0 }, { 50.0, 0.0 }, { 100.0, 0.0 } },
    control::PathClosure::open,
    control::SpeedProfileParams{ .cruise_speed = 8.0, .turning_radius = 3.0 });
}

// Drives the runner along the x axis from `from_x` to `to_x` at `speed`, one control step at a time, from `start` [s].
// Returns the time at the end.
auto drive_along_x(control::GuidanceRunner& runner, double start, double from_x, double to_x, double speed) -> double
{
  double time = start;
  for (double x = from_x; x <= to_x + 1e-9; x += speed * dt) {
    (void)runner.update(at_time(time, x, 0.0, 0.0, speed), steps, dt);
    time += dt;
  }
  return time;
}

auto fastest_near_x(const control::ReferenceTrajectory& reference, double x, double window) -> double
{
  double fastest = 0.0;
  for (const auto& point : reference.points) {
    if (std::abs(point.x - x) <= window) { fastest = std::max(fastest, point.speed); }
  }
  return fastest;
}
}// namespace

TEST_CASE("A route appended before the end of an open route takes the vehicle past the old end without a stop",
  "[guidance][append]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  constexpr int long_steps = 50;
  (void)runner.update(at_time(0.0, 90.0, 0.0, 0.0, 6.0), long_steps, dt);

  runner.append_waypoints({ { 140.0, 20.0 } });
  const auto reference = runner.update(at_time(0.1, 90.6, 0.0, 0.0, 6.0), long_steps, dt);

  CHECK(fastest_near_x(reference, 100.0, 1.0) > 3.0);
  CHECK(runner.status().route == 2);
}

TEST_CASE("A route appended after arrival starts a new leg from rest at the vehicle", "[guidance][append]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .arrival_dwell = 1.0 } };
  follow_straight_route(runner);
  observe_over(runner, 0.0, 1.5, 99.8, 0.0, 0.0);
  REQUIRE(runner.status().arrived);

  runner.append_waypoints({ { 100.0, 50.0 } });
  const auto reference = runner.update(at_time(1.6, 99.8, 0.0, 0.0, 0.0), steps, dt);

  CHECK_FALSE(runner.status().arrived);
  REQUIRE(runner.mission());
  const auto& waypoints = runner.mission()->course().waypoints();
  REQUIRE(waypoints.size() == 2);
  CHECK(waypoints.front().x == Approx(99.8));
  CHECK(waypoints.back().y == Approx(50.0));
  CHECK(reference.tracking == control::TrackingMode::position);
  CHECK(reference.points.front().speed == Approx(0.0));
  CHECK(reference.points.back().speed > 0.0);
}

TEST_CASE("Appending to a closed route is refused", "[guidance][append]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  runner.follow_waypoints({ { 0.0, 0.0 }, { 30.0, 0.0 }, { 30.0, 30.0 } }, control::PathClosure::closed, {});

  CHECK_THROWS_AS(runner.append_waypoints({ { 50.0, 50.0 } }), std::invalid_argument);
}

TEST_CASE("A route appended with no route to follow becomes the route, from the vehicle", "[guidance][append]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  (void)runner.update(at(5.0, 5.0, 0.0), steps, dt);

  runner.append_waypoints({ { 40.0, 5.0 } });

  CHECK(runner.status().mode == control::GuidanceMode::waypoints);
  REQUIRE(runner.mission());
  CHECK(runner.mission()->course().waypoints().front().x == Approx(5.0));
  CHECK(runner.status().route == 1);
}

TEST_CASE("The waypoint log keeps the records of earlier routes", "[guidance][log]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .arrival_dwell = 1.0 } };
  follow_three_waypoints(runner);
  const double time = drive_along_x(runner, 0.0, 0.0, 100.0, 5.0);
  observe_over(runner, time, time + 1.5, 100.0, 0.0, 0.0);
  REQUIRE(runner.status().waypoint_log.size() == 3);

  runner.follow_waypoints({ { 100.0, 0.0 }, { 100.0, 50.0 } }, control::PathClosure::open, {});

  const auto& log = runner.status().waypoint_log;
  REQUIRE(log.size() >= 3);
  for (std::size_t i = 0; i < 3; ++i) {
    CHECK(log[i].route == 1);
    CHECK(log[i].index == i);
    CHECK(log[i].record.within_tolerance);
  }
  CHECK(runner.status().route == 2);
}

TEST_CASE("Appended waypoints are logged under a new route, with their own indices", "[guidance][log]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_three_waypoints(runner);
  double time = drive_along_x(runner, 0.0, 0.0, 60.0, 5.0);

  runner.append_waypoints({ { 150.0, 0.0 }, { 200.0, 0.0 } });
  time = drive_along_x(runner, time, 60.5, 175.0, 5.0);

  const auto& log = runner.status().waypoint_log;
  REQUIRE(log.size() == 4);
  CHECK((log[0].route == 1 and log[0].index == 0));
  CHECK((log[1].route == 1 and log[1].index == 1));
  CHECK((log[2].route == 1 and log[2].index == 2));
  CHECK((log[3].route == 2 and log[3].index == 0));
  CHECK(log[2].record.closest_approach == Approx(0.0).margin(0.05));
}

TEST_CASE("The waypoint log leaves out searched waypoints and numbers the operator's waypoints without them",
  "[guidance][log]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .arrival_dwell = 1.0 } };
  runner.follow_waypoints({ { 0.0, 0.0 },
                            { 30.0, 0.0, control::WaypointKind::searched },
                            { 60.0, 0.0 },
                            { 80.0, 0.0, control::WaypointKind::searched },
                            { 100.0, 0.0 } },
    control::PathClosure::open,
    {});
  const double time = drive_along_x(runner, 0.0, 0.0, 100.0, 5.0);
  observe_over(runner, time, time + 1.5, 100.0, 0.0, 0.0);

  const auto& log = runner.status().waypoint_log;
  REQUIRE(log.size() == 3);
  for (std::size_t i = 0; i < 3; ++i) { CHECK(log[i].index == i); }
  CHECK(runner.status().arrived);
}

TEST_CASE("After arrival in Drive, the vehicle holds with the brakes and is not parked", "[guidance][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .arrival_dwell = 1.0 } };
  follow_straight_route(runner);
  observe_over(runner, 0.0, 1.5, 99.8, 0.0, 0.0);
  REQUIRE(runner.status().arrived);

  const auto reference = runner.update(at_time(1.6, 99.8, 0.0, 0.0, 0.0), steps, dt);

  CHECK(reference.tracking == control::TrackingMode::hold);
  CHECK(runner.status().gear == control::Gear::drive);
  CHECK_FALSE(runner.status().parked);
}

TEST_CASE("With no command, the guidance holds the vehicle where it stands", "[guidance][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };

  const auto reference = runner.update(at(5.0, 5.0, 0.7), steps, dt);

  CHECK(reference.tracking == control::TrackingMode::hold);
  CHECK(reference.points.front().yaw == Approx(0.7));
}

TEST_CASE("A reset of the route clears the waypoint log", "[guidance][log]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_three_waypoints(runner);
  (void)drive_along_x(runner, 0.0, 0.0, 60.0, 5.0);
  REQUIRE_FALSE(runner.status().waypoint_log.empty());

  runner.reset();

  CHECK(runner.status().waypoint_log.empty());
}

TEST_CASE("The waypoints after an append are those of the course that the append follows, and asking for them changes "
          "nothing",
  "[guidance][append]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_three_waypoints(runner);
  (void)drive_along_x(runner, 0.0, 0.0, 60.0, 5.0);
  const auto length_before = runner.mission()->course().path().length();

  const auto expected = runner.waypoints_after_append({ { 150.0, 20.0 } });

  CHECK(runner.status().route == 1);
  CHECK(runner.mission()->course().path().length() == Approx(length_before));

  runner.append_waypoints({ { 150.0, 20.0 } });
  const auto& followed = runner.mission()->course().waypoints();
  REQUIRE(expected.size() == followed.size());
  for (std::size_t i = 0; i < followed.size(); ++i) {
    CHECK(expected[i].x == Approx(followed[i].x));
    CHECK(expected[i].y == Approx(followed[i].y));
  }
}

TEST_CASE("A ready course is followed as a course from its waypoints is", "[guidance][ready_course]")
{
  const std::vector<control::Waypoint> waypoints{ { 0.0, 0.0 }, { 50.0, 10.0 }, { 100.0, 0.0 } };
  control::GuidanceRunner from_waypoints{ control::GuidanceParams{} };
  from_waypoints.follow_waypoints(waypoints, control::PathClosure::open, {});
  control::GuidanceRunner ready{ control::GuidanceParams{} };

  ready.follow_course(control::Course{ waypoints, control::PathClosure::open, {} });

  CHECK(ready.status().route == 1);
  CHECK(ready.course_origins() == from_waypoints.course_origins());
  CHECK(ready.mission()->course().speeds() == from_waypoints.mission()->course().speeds());
}

namespace {
const std::vector<control::Waypoint> appended{ { 150.0, 0.0 } };

// The course of an append, ready for the state of now.
auto ready_append(const control::GuidanceRunner& runner) -> control::Course
{
  return { runner.waypoints_after_append(appended), control::PathClosure::open, {} };
}
}// namespace

TEST_CASE("A ready append does not log the waypoints again that the vehicle passed since", "[guidance][ready_course]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_three_waypoints(runner);
  double time = drive_along_x(runner, 0.0, 0.0, 20.0, 5.0);
  auto course = ready_append(runner);
  const auto waypoint_count = course.waypoints().size();
  time = drive_along_x(runner, time, 20.0, 60.0, 5.0);
  const auto passed = runner.status().waypoint_log.size();

  runner.append_course(std::move(course), appended);
  (void)drive_along_x(runner, time, 60.0, 62.0, 5.0);

  CHECK(runner.mission()->course().waypoints().size() == waypoint_count);
  CHECK(runner.mission()->progress() == Approx(42.0).margin(1.0));
  CHECK(runner.status().waypoint_log.size() == passed);
}

TEST_CASE("After a ready append, the vehicle logs each waypoint of both routes once", "[guidance][ready_course]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_three_waypoints(runner);
  double time = drive_along_x(runner, 0.0, 0.0, 20.0, 5.0);
  auto course = ready_append(runner);
  time = drive_along_x(runner, time, 20.0, 60.0, 5.0);

  runner.append_course(std::move(course), appended);
  (void)drive_along_x(runner, time, 60.0, 150.0, 5.0);

  const auto& log = runner.status().waypoint_log;
  REQUIRE(log.size() == 4);
  CHECK(log[2].route == 1);
  CHECK(log[2].index == 2);
  CHECK(log[3].route == 2);
  CHECK(log[3].index == 0);
}

TEST_CASE("An append does not bend the leg that the vehicle is on", "[guidance][append]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  runner.follow_waypoints({ { 0.0, 0.0 }, { 1000.0, 0.0 } }, control::PathClosure::open, { .turning_radius = 3.0 });
  (void)drive_along_x(runner, 0.0, 0.0, 20.0, 5.0);

  runner.append_waypoints({ { 1000.0, 500.0 } });

  const auto points = runner.mission()->course().path().points();
  for (const auto& point : points) {
    if (point.x < 950.0 and point.y < 100.0) { REQUIRE(std::abs(point.y) < 0.1); }
  }
}

TEST_CASE("A ready append that the vehicle is off starts at the vehicle", "[guidance][ready_course]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_three_waypoints(runner);
  (void)drive_along_x(runner, 0.0, 0.0, 20.0, 5.0);
  auto course = ready_append(runner);
  (void)runner.update(at(60.0, 4.0, 0.0), steps, dt);

  runner.append_course(std::move(course), appended);

  CHECK(runner.mission()->course().waypoints().front().x == Approx(60.0));
  CHECK(runner.mission()->course().waypoints().front().y == Approx(4.0));
}

TEST_CASE("A ready append does not take a vehicle to a route that it left", "[guidance][ready_course]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_three_waypoints(runner);
  (void)drive_along_x(runner, 0.0, 0.0, 20.0, 5.0);
  auto course = ready_append(runner);
  runner.command_heading_speed({ .heading = 0.0, .speed = 1.0 });

  runner.append_course(std::move(course), appended);

  CHECK(runner.mission()->course().waypoints().size() == 2);
  CHECK(runner.mission()->course().waypoints().back().x == Approx(150.0));
}

namespace {
// A straight open route on flat known ground with brakes of 6 m/s², and an observation with a learned grip of 4 m/s².
void follow_known_ground_route(control::GuidanceRunner& runner)
{
  runner.follow_waypoints({ { 0.0, 0.0 }, { 100.0, 0.0 } },
    control::PathClosure::open,
    { .cruise_speed = 8.0,
      .max_deceleration = 2.0,
      .ground = control::GroundCapability{ .terrain = control::Terrain{},
        .body = { .rolling_resistance = 0.0, .drag_area = 0.0 },
        .limits = { .max_acceleration = 3.0, .max_deceleration = 6.0, .max_speed = 20.0 } } });
}

auto moving_on_known_ground(double x, double speed) -> control::GuidanceObservation
{
  return { .estimate = control::exact_estimate({ .x = x, .y = 0.0, .yaw = 0.0, .speed = speed }, 0.0), .ground = { .grip = 4.0 } };
}
}// namespace

TEST_CASE("An emergency stop while moving on a route brakes harder than Park, along the path", "[guidance][estop]")
{
  control::GuidanceRunner parked{ control::GuidanceParams{} };
  control::GuidanceRunner stopped{ control::GuidanceParams{} };
  follow_known_ground_route(parked);
  follow_known_ground_route(stopped);
  constexpr int long_steps = 50;

  parked.set_gear(control::Gear::park);
  stopped.emergency_stop();
  const auto comfortable = parked.update(moving_on_known_ground(10.0, 8.0), long_steps, dt);
  const auto urgent = stopped.update(moving_on_known_ground(10.0, 8.0), long_steps, dt);

  REQUIRE(urgent.tracking == control::TrackingMode::position);
  CHECK(hardest_braking(urgent) > 1.5 * hardest_braking(comfortable));
  for (const auto& point : urgent.points) { CHECK(point.y == Approx(0.0).margin(1e-6)); }
  CHECK(urgent.points.back().speed == Approx(0.0));
}

TEST_CASE("An emergency stop latches in Park, and Drive is refused until the stop is released", "[guidance][estop]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);

  runner.emergency_stop();

  CHECK(runner.status().emergency_stopped);
  CHECK(runner.status().gear == control::Gear::park);
  CHECK_THROWS_AS(runner.set_gear(control::Gear::drive), std::logic_error);
  CHECK(runner.status().gear == control::Gear::park);
}

TEST_CASE("Release of an emergency stop leaves the vehicle in Park, and Drive then follows the route",
  "[guidance][estop]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  runner.emergency_stop();

  runner.release_emergency_stop();

  CHECK_FALSE(runner.status().emergency_stopped);
  CHECK(runner.status().gear == control::Gear::park);
  runner.set_gear(control::Gear::drive);
  CHECK(runner.status().gear == control::Gear::drive);
}

TEST_CASE("A route sent during an emergency stop is taken, and the vehicle stays stopped", "[guidance][estop]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  runner.emergency_stop();

  runner.follow_waypoints({ { 0.0, 0.0 }, { 0.0, 50.0 } },
    control::PathClosure::open,
    control::SpeedProfileParams{ .cruise_speed = 8.0, .turning_radius = 3.0 });
  const auto reference = runner.update(at(0.0, 0.0, std::numbers::pi / 2.0), steps, dt);

  CHECK(runner.status().route == 2);
  CHECK(runner.status().emergency_stopped);
  CHECK(reference.tracking == control::TrackingMode::hold);
}

TEST_CASE("A reset of the route keeps the emergency stop latched", "[guidance][estop]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  runner.emergency_stop();

  runner.reset();

  CHECK(runner.status().emergency_stopped);
  CHECK(runner.status().gear == control::Gear::park);
}

namespace {
// Reports solves to `runner` every 0.05 s from `start` for `seconds`, all usable or all failed.
void report_solves(control::GuidanceRunner& runner, double start, double seconds, bool usable)
{
  for (double time = start; time < start + seconds - 1e-9; time += 0.05) { runner.report_solve(time, usable); }
}
}// namespace

TEST_CASE("Solves that fail without a break for the solver failure time engage the emergency stop", "[guidance][estop]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .solver_failure_time = 0.5 } };
  follow_straight_route(runner);

  report_solves(runner, 0.0, 0.6, false);

  CHECK(runner.status().emergency_stopped);
  REQUIRE(runner.status().emergency_stop_cause.has_value());
  CHECK(*runner.status().emergency_stop_cause == control::EmergencyStopCause::solver_failures);
  CHECK(runner.status().gear == control::Gear::park);
}

TEST_CASE("A usable solve between failures starts the failure time again", "[guidance][estop]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .solver_failure_time = 0.5 } };
  follow_straight_route(runner);

  report_solves(runner, 0.0, 0.4, false);
  runner.report_solve(0.4, true);
  report_solves(runner, 0.45, 0.4, false);

  CHECK_FALSE(runner.status().emergency_stopped);
}

TEST_CASE("An operator emergency stop names the operator as its cause, and the release clears the cause",
  "[guidance][estop]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);

  runner.emergency_stop();
  REQUIRE(runner.status().emergency_stop_cause.has_value());
  CHECK(*runner.status().emergency_stop_cause == control::EmergencyStopCause::operator_command);

  runner.release_emergency_stop();
  CHECK_FALSE(runner.status().emergency_stop_cause.has_value());
}

TEST_CASE("After the release of a solver emergency stop, a new run of failures is needed to stop again",
  "[guidance][estop]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .solver_failure_time = 0.5 } };
  follow_straight_route(runner);
  report_solves(runner, 0.0, 0.6, false);
  runner.release_emergency_stop();

  report_solves(runner, 0.6, 0.3, false);

  CHECK_FALSE(runner.status().emergency_stopped);
}

TEST_CASE("A cleared route leaves a vehicle at rest held where it stands, with no route", "[guidance][clear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  (void)runner.update(at(40.0, 0.0, 0.0), steps, dt);

  runner.clear_command();
  const auto reference = runner.update(at(40.0, 0.0, 0.0), steps, dt);

  CHECK_FALSE(runner.mission());
  CHECK(runner.status().mode == control::GuidanceMode::waypoints);
  CHECK(reference.tracking == control::TrackingMode::hold);
  CHECK(reference.points.back().x == Approx(40.0));
}

TEST_CASE("A moving vehicle keeps its route when it is asked to clear it", "[guidance][clear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  (void)runner.update(at(40.0, 0.0, 0.0, 5.0), steps, dt);

  CHECK_THROWS_AS(runner.clear_command(), std::logic_error);
  CHECK(runner.mission());
}

TEST_CASE("A route sent after a clear drives the vehicle", "[guidance][clear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  follow_straight_route(runner);
  (void)runner.update(at(40.0, 0.0, 0.0), steps, dt);
  runner.clear_command();

  follow_straight_route(runner);
  CHECK(runner.update(at(40.0, 0.0, 0.0), steps, dt).tracking == control::TrackingMode::position);
}

TEST_CASE("A clear also ends a heading command", "[guidance][clear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  runner.command_heading_speed({ .heading = 0.0, .speed = 3.0 });
  runner.clear_command();
  CHECK(runner.update(at(0.0, 0.0, 0.0), steps, dt).tracking == control::TrackingMode::hold);
  CHECK(runner.heading_command().speed == 0.0);
}

TEST_CASE("A vehicle beside its course stops on its own heading, not on the course", "[guidance][gear]")
{
  // The controller would drive on to reach a stop on the course 8 m to the side.
  for (const bool emergency : { false, true }) {
    CAPTURE(emergency);
    control::GuidanceRunner runner{ control::GuidanceParams{} };
    follow_straight_route(runner);
    if (emergency) {
      runner.emergency_stop();
    } else {
      runner.set_gear(control::Gear::park);
    }

    const auto reference = runner.update(at(40.0, -8.0, 0.2, 3.0), 60, dt);

    for (const auto& point : reference.points) { CHECK(point.yaw == Approx(0.2)); }
    CHECK(reference.points.front().y == Approx(-8.0));
    CHECK(reference.points.back().speed < 1e-6);
  }
}

TEST_CASE("In reverse, a route goes at the highest speed in reverse at most", "[guidance][reverse]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  const control::SpeedProfileParams profile{ .cruise_speed = 8.0, .max_reverse_speed = 1.5 };
  const auto cruise = [&] { return runner.mission()->course().speed_at(50.0); };

  runner.set_travel_direction(control::TravelDirection::reverse);
  runner.follow_waypoints({ { 0.0, 0.0 }, { 100.0, 0.0 } }, control::PathClosure::open, profile);
  CHECK(cruise() == Approx(1.5));
  CHECK(runner.speed_profile() == profile);

  runner.follow_course(control::Course{ { { 0.0, 0.0 }, { 100.0, 0.0 } }, control::PathClosure::open, profile });
  CHECK(cruise() == Approx(1.5));

  runner.set_travel_direction(control::TravelDirection::forward);
  CHECK(cruise() == Approx(8.0));
  CHECK(runner.speed_profile() == profile);
}

TEST_CASE("In reverse, the zones see the outline of the body behind the heading of the travel", "[guidance][reverse]")
{
  // The body reaches 4 m ahead of base_link and 1 m behind it. The zone begins 2 m east of base_link.
  const costmap::Footprint outline{ .outline = { { 4.0, 1.0 }, { -1.0, 1.0 }, { -1.0, -1.0 }, { 4.0, -1.0 } } };
  const std::vector<costmap::Zone> zones{
    { .kind = costmap::ZoneKind::keep_out, .boundary = { { 2.0, -5.0 }, { 20.0, -5.0 }, { 20.0, 5.0 }, { 2.0, 5.0 } } }
  };
  const auto breaks_zone = [&](double heading_of_travel, bool zones_first) {
    control::GuidanceRunner runner{ control::GuidanceParams{} };
    if (zones_first) { runner.set_zones(zones, outline); }
    runner.set_travel_direction(control::TravelDirection::reverse);
    if (not zones_first) { runner.set_zones(zones, outline); }
    (void)runner.update(at(0.0, 0.0, heading_of_travel), steps, dt);
    return runner.status().zone_breach.has_value();
  };

  for (const bool zones_first : { true, false }) {
    CHECK_FALSE(breaks_zone(0.0, zones_first));
    CHECK(breaks_zone(std::numbers::pi, zones_first));
  }
}

TEST_CASE("A vehicle that holds keeps its place and its heading when its direction of travel changes",
  "[guidance][reverse]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  runner.set_gear(control::Gear::park);
  (void)runner.update(at(10.0, 0.0, 0.1), steps, dt);

  runner.set_travel_direction(control::TravelDirection::reverse);
  const auto reference = runner.update(at(10.0, 0.0, 0.1 + std::numbers::pi), steps, dt);

  REQUIRE(reference.tracking == control::TrackingMode::hold);
  CHECK(std::cos(reference.points.front().yaw - 0.1 - std::numbers::pi) == Approx(1.0));
}
