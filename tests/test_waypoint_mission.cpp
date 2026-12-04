#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <vector>

#include "control/waypoint_mission.hpp"

using Catch::Approx;

namespace {
const std::vector<control::Waypoint> waypoints{ { 0, 0 }, { 20, 0 }, { 40, 10 }, { 60, 10 } };

auto make_mission(control::PathClosure closure) -> control::WaypointMission
{
  return control::WaypointMission{ control::Course{ waypoints, closure, control::SpeedProfileParams{} }, 1.0 };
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
