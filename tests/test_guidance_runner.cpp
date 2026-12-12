#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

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
    runner.update({ .measured_at = 0.0, .measured = { .x = 5.0, .y = -2.0, .yaw = 0.3, .speed = 1.0 } }, steps, dt);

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
  return { .measured_at = 0.0, .measured = { .x = x, .y = y, .yaw = yaw, .speed = speed } };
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
void hold_still(control::GuidanceRunner& runner, double duration, const control::LearnedGround& learned = {})
{
  for (double time = 0.0; time <= duration; time += dt) {
    const control::GuidanceObservation observation{
      .measured_at = time, .measured = { .x = 10.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 }, .learned = learned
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
  CHECK_FALSE(report.route_judged);
}

TEST_CASE("A stall report judges the rest of the route within the grip that the observation carries",
  "[guidance][impasse]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .impasse = { .stall_time = 5.0 } } };
  // A 12% climb, within the grip of the map and beyond a learned grip of 1 m/s².
  runner.follow_waypoints({ { 0.0, 0.0 }, { 100.0, 0.0 } },
    control::PathClosure::open,
    { .cruise_speed = 8.0,
      .ground = control::GroundCapability{ .terrain = control::Terrain{ .grade_east = 0.12 },
        .body = { .rolling_resistance = 0.0, .drag_area = 0.0 },
        .limits = { .max_acceleration = 3.0, .max_deceleration = 6.0, .max_speed = 20.0 } } });

  hold_still(runner, 6.0, { .grip = 1.0 });

  REQUIRE(runner.status().impasse_reports.size() == 1);
  const auto& report = runner.status().impasse_reports.front();
  CHECK(report.route_judged);
  REQUIRE(report.route_impasse.has_value());
  CHECK(report.route_impasse->kind == control::ImpasseKind::climb);
}

namespace {
// Gives the runner one observation every control step from `start` [s] to `end` [s], at `position` and `speed`.
void observe_over(control::GuidanceRunner& runner, double start, double end, double x, double y, double speed)
{
  for (double time = start; time <= end + 1e-9; time += dt) {
    (void)runner.update({ .measured_at = time, .measured = { .x = x, .y = y, .yaw = 0.0, .speed = speed } }, steps, dt);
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
