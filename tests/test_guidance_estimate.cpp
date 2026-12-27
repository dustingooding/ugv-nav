#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <variant>
#include <vector>

#include "control/guidance_runner.hpp"

using Catch::Approx;
using control::EstimateStatus;
using control::StopCause;

namespace {
constexpr int steps = 60;
constexpr double dt = 0.1;
constexpr double cruise = 8.0;// [m/s]

auto profile() -> control::SpeedProfileParams
{
  return { .cruise_speed = cruise, .max_deceleration = 2.0, .turning_radius = 3.0, .min_turning_radius = 2.5 };
}

auto runner_east(std::vector<costmap::Zone> zones = {}) -> control::GuidanceRunner
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .lethal_margin = 1.0 } };
  runner.set_speed_profile(profile());
  runner.set_zones(std::move(zones), { { { -1.0, -1.0 }, { 1.0, -1.0 }, { 1.0, 1.0 }, { -1.0, 1.0 } } });
  runner.follow_waypoints({ { 0.0, 0.0 }, { 200.0, 0.0 } }, control::PathClosure::open, profile());
  return runner;
}

const costmap::Zone pond{ "pond",
  costmap::ZoneKind::keep_out,
  { { 50.0, -5.0 }, { 60.0, -5.0 }, { 60.0, 5.0 }, { 50.0, 5.0 } } };

auto at(double x, double speed, double deviation, EstimateStatus position = EstimateStatus::aligned)
  -> control::GuidanceObservation
{
  auto estimate = control::exact_estimate({ .x = x, .y = 0.0, .yaw = 0.0, .speed = speed }, 0.0);
  estimate.pose_covariance.diagonal().head<2>().setConstant(deviation * deviation);
  estimate.status.position = position;
  return { .estimate = estimate };
}

auto stopping_for(const control::GuidanceRunner& runner) -> std::optional<control::StopRequest>
{
  const auto* stopping = std::get_if<control::Stopping>(&runner.status().motion);
  return stopping ? std::optional{ stopping->stop } : std::nullopt;
}
}// namespace

TEST_CASE("Guidance adds two standard deviations of the position to its margin at a zone", "[guidance][estimate]")
{
  auto exact = runner_east({ pond });
  auto uncertain = runner_east({ pond });
  (void)exact.update(at(20.0, cruise, 0.0), steps, dt);
  (void)uncertain.update(at(20.0, cruise, 1.0), steps, dt);

  REQUIRE(stopping_for(exact).has_value());
  REQUIRE(stopping_for(uncertain).has_value());
  CHECK(*stopping_for(exact)->place - *stopping_for(uncertain)->place == Approx(2.0));
  CHECK_FALSE(uncertain.status().urgent_stop);
}

TEST_CASE("An uncertain position beside a zone is no breach", "[guidance][estimate]")
{
  auto runner = runner_east({ pond });
  (void)runner.update(at(47.0, 0.0, 3.0), steps, dt);
  CHECK_FALSE(runner.status().zone_breach.has_value());
}

TEST_CASE("In dead reckoning the vehicle drives on, and slower as the position gets less certain",
  "[guidance][estimate]")
{
  const auto speed_with = [](double deviation, EstimateStatus status) {
    auto runner = runner_east();
    const auto reference = runner.update(at(50.0, cruise, deviation, status), steps, dt);
    CHECK(std::holds_alternative<control::Driving>(runner.status().motion));
    return reference.points.back().speed;
  };
  CHECK(speed_with(2.4, EstimateStatus::dead_reckoning) == Approx(cruise));
  CHECK(speed_with(3.75, EstimateStatus::dead_reckoning) == Approx(cruise * 2.0 / 3.0).margin(0.05));
  CHECK(speed_with(4.99, EstimateStatus::dead_reckoning) == Approx(cruise / 3.0).margin(0.1));
  CHECK(speed_with(4.99, EstimateStatus::aligned) == Approx(cruise));
}

TEST_CASE("A lost position stops the vehicle in comfort along its path", "[guidance][estimate]")
{
  for (const auto& observation : { at(50.0, cruise, 5.1, EstimateStatus::dead_reckoning),
         at(50.0, cruise, 0.0, EstimateStatus::invalid) }) {
    auto runner = runner_east();
    (void)runner.update(observation, steps, dt);
    const auto stop = stopping_for(runner);
    REQUIRE(stop.has_value());
    CHECK(stop->cause == StopCause::position_lost);
    CHECK(stop->kind == control::StopKind::comfortable);
    CHECK(stop->way == control::StopWay::course);
  }
}

TEST_CASE("The hold of a lost position ends when the position is back", "[guidance][estimate]")
{
  auto runner = runner_east();
  (void)runner.update(at(50.0, 0.0, 5.1, EstimateStatus::dead_reckoning), steps, dt);
  const auto* hold = std::get_if<control::Holding>(&runner.status().motion);
  REQUIRE(hold != nullptr);
  CHECK(hold->cause == StopCause::position_lost);

  const auto reference = runner.update(at(50.0, 0.0, 0.02), steps, dt);

  CHECK(std::holds_alternative<control::Driving>(runner.status().motion));
  CHECK(reference.points.back().speed > 1.0);
}

TEST_CASE("A lost position is not back when its deviation falls a little without a fix", "[guidance][estimate]")
{
  auto runner = runner_east();
  (void)runner.update(at(50.0, 0.0, 5.1, EstimateStatus::dead_reckoning), steps, dt);
  (void)runner.update(at(50.0, 0.0, 4.9, EstimateStatus::dead_reckoning), steps, dt);
  CHECK(std::holds_alternative<control::Holding>(runner.status().motion));

  (void)runner.update(at(50.0, 0.0, 4.9), steps, dt);
  CHECK(std::holds_alternative<control::Driving>(runner.status().motion));
}

TEST_CASE("A vehicle that lost its position still stops short of a zone", "[guidance][estimate]")
{
  auto runner = runner_east({ pond });
  (void)runner.update(at(46.0, cruise, 5.1, EstimateStatus::dead_reckoning), steps, dt);
  REQUIRE(stopping_for(runner).has_value());
  CHECK(stopping_for(runner)->cause == StopCause::near_block);
  CHECK(runner.status().urgent_stop);
}

TEST_CASE("The vehicle crawls until its heading is aligned, once from the start", "[guidance][estimate]")
{
  auto runner = runner_east();
  auto observation = at(0.0, 0.0, 0.0);
  observation.estimate.status.heading = EstimateStatus::initializing;
  CHECK(runner.update(observation, steps, dt).points.back().speed <= 1.0 + 1e-9);

  (void)runner.update(at(5.0, 1.0, 0.0), steps, dt);
  observation.estimate.state = { .x = 10.0, .speed = cruise };
  CHECK(runner.update(observation, steps, dt).points.back().speed == Approx(cruise));
}

TEST_CASE("The crawl of a vehicle with no aligned heading is a setting", "[guidance][estimate]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .crawl_speed = 0.4 } };
  runner.set_speed_profile(profile());
  runner.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  auto observation = at(0.0, 0.0, 0.0);
  observation.estimate.status.heading = EstimateStatus::initializing;
  CHECK(runner.update(observation, steps, dt).points.back().speed == Approx(0.4));
}

TEST_CASE("A heading command crawls too until the heading is aligned", "[guidance][estimate]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{} };
  runner.set_speed_profile(profile());
  runner.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  auto observation = at(0.0, 0.0, 0.0);
  observation.estimate.status.heading = EstimateStatus::initializing;
  CHECK(runner.update(observation, steps, dt).points.back().speed <= 1.0 + 1e-9);
}

namespace {
// The speed that the guidance asks for at the end of its horizon, `since` seconds after the backup took over, on ground
// that rises by `grade` to the east.
auto speed_on_backup(control::GuidanceRunner& runner, double speed, double since, double grade = 0.0) -> double
{
  auto observation = at(50.0, speed, 0.1);
  observation.estimate.from_backup = true;
  observation.estimate.slope = control::GroundSlope{ .east = grade };
  (void)runner.update(observation, steps, dt);
  observation.estimate.valid_at += since;
  return runner.update(observation, steps, dt).points.back().speed;
}
}// namespace

TEST_CASE("On an estimate of the backup, the vehicle drives on at the reduced speed", "[guidance][estimate]")
{
  auto runner = runner_east();

  CHECK(speed_on_backup(runner, 4.0, 30.0) == Approx(cruise * control::GuidanceParams{}.backup_speed_share).margin(0.05));
  CHECK(std::holds_alternative<control::Driving>(runner.status().motion));
}

TEST_CASE("When the backup takes over, the vehicle slows gently and not at once", "[guidance][estimate]")
{
  auto runner = runner_east();
  CHECK(speed_on_backup(runner, cruise, 2.0) == Approx(cruise - 1.0).margin(0.05));
}

TEST_CASE("On a steep descent the backup does not slow the vehicle, because the brakes already carry the slope",
  "[guidance][estimate]")
{
  auto on_steep_descent = runner_east();
  auto on_slight_descent = runner_east();

  CHECK(speed_on_backup(on_steep_descent, cruise, 2.0, -0.15) == Approx(cruise));
  CHECK(speed_on_backup(on_slight_descent, cruise, 2.0, -0.025) == Approx(cruise - 0.5).margin(0.05));
}

TEST_CASE("On an estimate of the backup, a heading command drives at the reduced speed", "[guidance][estimate]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .backup_speed_share = 0.25 } };
  runner.set_speed_profile(profile());
  runner.command_heading_speed({ .heading = 0.0, .speed = 4.0 });

  CHECK(speed_on_backup(runner, 4.0, 30.0) == Approx(1.0).margin(0.05));
}

TEST_CASE("When its own filter works again, the vehicle drives at its full speed", "[guidance][estimate]")
{
  auto runner = runner_east();
  (void)speed_on_backup(runner, 4.0, 30.0);

  CHECK(runner.update(at(50.0, cruise, 0.1), steps, dt).points.back().speed == Approx(cruise));
}
