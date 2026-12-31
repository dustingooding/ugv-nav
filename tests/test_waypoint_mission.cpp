#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <vector>

#include "control/waypoint_mission.hpp"

using Catch::Approx;

namespace {
const std::vector<control::Waypoint> waypoints{ { 0, 0 }, { 20, 0 }, { 40, 10 }, { 60, 10 } };

auto make_mission(control::PathClosure closure) -> control::WaypointMission
{
  return control::WaypointMission{ control::Course{ waypoints, closure, control::SpeedProfileParams{} }, control::WaypointMissionParams{} };
}

// Gives the mission poses along the path, offset to the left. The last pose has `final_speed`.
void drive_along(control::WaypointMission& mission, double lateral_offset, double final_speed)
{
  const auto& path = mission.course().path();
  const double step = 0.05;
  double time = 0.0;
  for (double s = 0.0; s <= path.length(); s += step) {
    const auto point = path.sample(s);
    mission.update({ .x = point.x - lateral_offset * std::sin(point.yaw),
                     .y = point.y + lateral_offset * std::cos(point.yaw),
                     .yaw = point.yaw,
                     .speed = s + step > path.length() ? final_speed : 5.0 },
      time);
    time += 0.01;
  }
}
}// namespace

TEST_CASE("Driving exactly along an open course achieves every waypoint and completes", "[mission]")
{
  auto mission = make_mission(control::PathClosure::open);

  drive_along(mission, 0.0, 0.0);

  REQUIRE(mission.history().size() == waypoints.size());
  for (const auto& record : mission.history()) {
    CHECK(record.within_tolerance);
    CHECK(record.closest_approach < 0.05);
  }
  CHECK(mission.completed());
}

TEST_CASE("A vehicle that rolls back near the last waypoint has not arrived", "[mission]")
{
  auto mission = make_mission(control::PathClosure::open);
  const auto& path = mission.course().path();
  double time = 0.0;
  for (double s = 0.0; s <= path.length() - 0.3; s += 0.05) {
    const auto point = path.sample(s);
    mission.update({ .x = point.x, .y = point.y, .yaw = point.yaw, .speed = 5.0 }, time += 0.01);
  }
  const auto near_the_end = path.sample(path.length() - 0.3);
  mission.update({ .x = near_the_end.x, .y = near_the_end.y, .yaw = near_the_end.yaw, .speed = -1.0 }, time += 0.01);
  CHECK_FALSE(mission.completed());
  mission.update({ .x = near_the_end.x, .y = near_the_end.y, .yaw = near_the_end.yaw, .speed = 0.0 }, time += 0.01);
  CHECK(mission.completed());
}

TEST_CASE("Driving two meters off the path records missed waypoints with their closest approach", "[mission]")
{
  auto mission = make_mission(control::PathClosure::open);

  drive_along(mission, 2.0, 0.0);

  REQUIRE(mission.history().size() >= 3);
  CHECK_FALSE(mission.history()[1].within_tolerance);
  CHECK(mission.history()[1].closest_approach == Approx(2.0).margin(0.1));
}

TEST_CASE("Lateral error is positive to the left of the path", "[mission]")
{
  auto mission = make_mission(control::PathClosure::open);

  drive_along(mission, 2.0, 0.0);

  CHECK(mission.lateral_error() == Approx(2.0).margin(0.1));
}

TEST_CASE("Driving a full lap of a closed course counts a lap and keeps the mission going", "[mission]")
{
  auto mission = make_mission(control::PathClosure::closed);

  drive_along(mission, 0.0, 5.0);
  mission.update({ .x = 0.5, .y = 0.0, .yaw = 0.0, .speed = 5.0 }, 100.0);

  CHECK(mission.laps() == 1);
  CHECK_FALSE(mission.completed());
}

namespace {
// Drives an open course to `short_of` [m] before its end, then holds there at `final_speed`.
auto stop_short_of_the_end(control::WaypointMissionParams params, double short_of, double final_speed) -> bool
{
  control::WaypointMission mission{ control::Course{ waypoints, control::PathClosure::open, control::SpeedProfileParams{} },
    params };
  const auto& path = mission.course().path();
  double time = 0.0;
  for (double s = 0.0; s <= path.length() - short_of; s += 0.05) {
    const auto point = path.sample(s);
    mission.update({ .x = point.x, .y = point.y, .yaw = point.yaw, .speed = 5.0 }, time);
    time += 0.01;
  }
  const auto stop = path.sample(path.length() - short_of);
  mission.update({ .x = stop.x, .y = stop.y, .yaw = stop.yaw, .speed = final_speed }, time);
  return mission.completed();
}
}// namespace

TEST_CASE("An open course completes near its last waypoint only below the stopped speed of the mission", "[mission]")
{
  CHECK(stop_short_of_the_end({ .tolerance = 1.0, .stopped_speed = 0.2 }, 0.6, 0.15));
  CHECK_FALSE(stop_short_of_the_end({ .tolerance = 1.0, .stopped_speed = 0.1 }, 0.6, 0.15));
  CHECK_FALSE(stop_short_of_the_end({ .tolerance = 0.5, .stopped_speed = 0.2 }, 0.6, 0.0));
}

namespace {
auto mission_with_middle(control::WaypointKind kind) -> control::WaypointMission
{
  const std::vector<control::Waypoint> route{ { 0, 0 }, { 20, 0 }, { 40, 10, kind }, { 60, 10 } };
  return control::WaypointMission{ control::Course{ route, control::PathClosure::open, control::SpeedProfileParams{} },
    control::WaypointMissionParams{ .tolerance = 1.0 } };
}

// Drives along the path, 3 m to its left near the third waypoint and on it elsewhere, and stops at the end.
void drive_wide_of_third(control::WaypointMission& mission)
{
  const auto& path = mission.course().path();
  const double third = mission.course().waypoint_distances()[2];
  double time = 0.0;
  for (double s = 0.0; s <= path.length(); s += 0.05) {
    const auto point = path.sample(s);
    const double offset = std::abs(s - third) < 5.0 ? 3.0 : 0.0;
    mission.update({ .x = point.x - offset * std::sin(point.yaw),
                     .y = point.y + offset * std::cos(point.yaw),
                     .yaw = point.yaw,
                     .speed = s + 0.05 > path.length() ? 0.0 : 5.0 },
      time);
    time += 0.01;
  }
}
}// namespace

TEST_CASE("A suggested waypoint missed by more than the tolerance does not fail the mission", "[mission][kind]")
{
  auto mission = mission_with_middle(control::WaypointKind::suggested);

  drive_wide_of_third(mission);

  REQUIRE(mission.completed());
  REQUIRE(mission.history().size() == 4);
  CHECK(mission.history()[2].kind == control::WaypointKind::suggested);
  CHECK_FALSE(mission.history()[2].within_tolerance);
  CHECK(control::mission_passed(mission.history()));
}

TEST_CASE("A required waypoint missed by more than the tolerance fails the mission", "[mission][kind]")
{
  auto mission = mission_with_middle(control::WaypointKind::required);

  drive_wide_of_third(mission);

  REQUIRE(mission.completed());
  CHECK(mission.history()[2].kind == control::WaypointKind::required);
  CHECK_FALSE(control::mission_passed(mission.history()));
}

namespace {
// The figure eight of config/scenarios/figure_eight.json: it starts and ends at (45, 20) heading north-east, and
// crosses that point halfway round heading north-west.
const std::vector<control::Waypoint> figure_eight{ { 45, 20 },
  { 60.307337295, 34.142135624 },
  { 73.284271247, 40 },
  { 81.9551813, 34.142135624 },
  { 85, 20 },
  { 81.9551813, 5.857864376 },
  { 73.284271247, 0 },
  { 60.307337295, 5.857864376 },
  { 45, 20 },
  { 29.692662705, 34.142135624 },
  { 16.715728753, 40 },
  { 8.0448187, 34.142135624 },
  { 5, 20 },
  { 8.0448187, 5.857864376 },
  { 16.715728753, 0 },
  { 29.692662705, 5.857864376 } };

auto figure_eight_mission() -> control::WaypointMission
{
  return control::WaypointMission{ control::Course{ figure_eight, control::PathClosure::closed, control::SpeedProfileParams{} },
    control::WaypointMissionParams{} };
}
}// namespace

TEST_CASE("A closed course starts at its start from a first pose just short of the seam", "[mission]")
{
  // A position error puts the first pose 0.07 m before the start, on the last stretch of the loop.
  auto mission = figure_eight_mission();

  mission.update({ .x = 44.95, .y = 19.95, .yaw = std::numbers::pi / 4.0, .speed = 0.0 }, 0.0);

  CHECK(std::abs(mission.traveled()) < 0.5);
}

TEST_CASE("A course that crosses itself at the first pose starts on the branch along the heading", "[mission]")
{
  // A position error puts the first pose on the branch that crosses the start heading north-west.
  auto mission = figure_eight_mission();

  mission.update({ .x = 44.9, .y = 20.1, .yaw = std::numbers::pi / 4.0, .speed = 0.0 }, 0.0);

  CHECK(std::abs(mission.traveled()) < 0.5);
}
