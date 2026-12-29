#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <numbers>
#include <utility>
#include <vector>

#include "control/guidance_runner.hpp"

using Catch::Approx;

namespace {
constexpr int steps = 40;
constexpr double dt = 0.1;
constexpr double most_offset = 4.0;// [m]
const costmap::Footprint two_meter_square{ { { -1.0, -1.0 }, { 1.0, -1.0 }, { 1.0, 1.0 }, { -1.0, 1.0 } } };

// A stream along the x axis, between two places.
struct Stream
{
  double begin{ 40.0 };
  double end{ 80.0 };
  double half_width{ 1.0 };

  [[nodiscard]] auto covers(double x, double y) const -> bool { return x >= begin and x <= end and std::abs(y) <= half_width; }
};

using Places = std::function<bool(costmap::Point)>;
const Places nowhere = [](costmap::Point) { return false; };

// The local map of a vehicle that sees `stream`, and dry ground everywhere else. `rock` is lethal.
auto map_of(const Stream& stream, const Places& rock = nowhere, double confidence = 0.9) -> std::shared_ptr<costmap::Costmap>
{
  auto map = std::make_shared<costmap::Costmap>(
    costmap::GridGeometry{ .origin_x = -30.0, .origin_y = -30.0, .resolution = 0.5, .columns = 120, .rows = 120 },
    costmap::CostmapParams{},
    two_meter_square);
  map->set_layer("ground", [=](costmap::Point center) -> costmap::Estimate {
    if (rock(center)) { return { .value = costmap::lethal, .confidence = 1.0 }; }
    return { .value = stream.covers(center.x, center.y) ? 80.0 : 7.0, .confidence = confidence };
  });
  map->rebuild();
  return map;
}

auto ground_of(const Stream& stream) -> std::shared_ptr<costmap::GroundMap>
{
  auto ground = std::make_shared<costmap::GroundMap>();
  ground->set_source(
    "sensed",
    [=](double x, double y) -> costmap::GroundSample {
      const bool wet = stream.covers(x, y);
      return { .grip = costmap::Estimate{ .value = wet ? 0.4 : 1.0, .confidence = 0.9 },
        .drag = costmap::Estimate{ .value = wet ? 4.0 : 1.0, .confidence = 0.9 } };
    },
    costmap::GroundSourceKind::sensed);
  return ground;
}

auto profile(double stated_grip = 1.0) -> control::SpeedProfileParams
{
  return { .cruise_speed = 5.0,
    .max_lateral_acceleration = 2.0,
    .max_deceleration = 2.0,
    .turning_radius = 6.0,
    .min_turning_radius = 5.0,
    .ground = control::GroundCapability{ .body = { .mass = 1000.0, .traction_coefficient = 0.9 },
      .limits = { .max_acceleration = 3.0, .max_deceleration = 5.0 },
      .surface = { .grip = stated_grip } } };
}

auto params(bool enabled = true) -> control::GuidanceParams
{
  control::GuidanceParams result{};
  result.shift = { .enabled = enabled, .most_offset = most_offset };
  return result;
}

// A vehicle on a straight route east, which follows its reference exactly.
class Drive
{
public:
  Drive(const control::GuidanceParams& settings,
    std::shared_ptr<costmap::Costmap> map,
    const Stream& stream = {},
    std::vector<control::Waypoint> waypoints = { { 0.0, 0.0 }, { 120.0, 0.0 } },
    double stated_grip = 1.0)
    : runner{ settings }
  {
    runner.set_local_costmap(std::move(map));
    runner.set_local_ground(ground_of(stream));
    runner.follow_waypoints(waypoints, control::PathClosure::open, profile(stated_grip));
  }

  void step()
  {
    const auto reference = runner.update({ .estimate = control::exact_estimate(state, time) }, steps, dt);
    const auto& next = reference.points[1];
    state = { .x = next.x, .y = next.y, .yaw = next.yaw, .speed = next.speed };
    time += dt;
    trace.push_back(state);
  }

  void to(double x)
  {
    for (int i = 0; i < 2000 and state.x < x; ++i) { step(); }
  }

  // [m] The largest distance from the route between two places.
  [[nodiscard]] auto most_beside(double from, double to) const -> double
  {
    double most = 0.0;
    for (const auto& passed : trace) {
      if (passed.x >= from and passed.x <= to) { most = std::max(most, std::abs(passed.y)); }
    }
    return most;
  }

  [[nodiscard]] auto least_beside(double from, double to) const -> double
  {
    double least = 1e9;
    for (const auto& passed : trace) {
      if (passed.x >= from and passed.x <= to) { least = std::min(least, std::abs(passed.y)); }
    }
    return least;
  }

  control::GuidanceRunner runner;
  control::VehicleState state{};
  double time{};
  std::vector<control::VehicleState> trace;
};
}// namespace

TEST_CASE("Shift: the vehicle drives beside a stream that its map did not have, and comes back", "[shift]")
{
  Drive drive{ params(), map_of({}) };
  drive.to(119.0);

  REQUIRE(drive.state.x >= 119.0);
  CHECK(drive.least_beside(43.0, 77.0) >= 1.5);
  CHECK(drive.most_beside(0.0, 119.0) <= most_offset);
  CHECK(drive.most_beside(0.0, 10.0) < 0.01);
  CHECK(drive.most_beside(105.0, 119.0) < 0.05);
}

TEST_CASE("Shift: the way of the vehicle has no steps", "[shift]")
{
  Drive drive{ params(), map_of({}) };
  drive.to(119.0);

  for (std::size_t i = 1; i < drive.trace.size(); ++i) {
    CAPTURE(drive.trace[i].x);
    CHECK(std::abs(drive.trace[i].y - drive.trace[i - 1].y) < 0.15);
    CHECK(std::abs(drive.trace[i].yaw - drive.trace[i - 1].yaw) < 0.05);
  }
}

TEST_CASE("Shift: without the switch the vehicle stays on its path", "[shift]")
{
  Drive drive{ params(false), map_of({}) };
  drive.to(119.0);
  CHECK(drive.most_beside(0.0, 119.0) < 1e-6);
}

TEST_CASE("Shift: the vehicle stays on a path whose ground is as the map says", "[shift]")
{
  Drive drive{ params(), map_of({}), {}, { { 0.0, 0.0 }, { 120.0, 0.0 } }, 0.4 };
  auto wet = profile(0.4);
  wet.ground->surface.drag = 4.0;
  drive.runner.set_speed_profile(wet);
  drive.to(119.0);
  CHECK(drive.most_beside(0.0, 119.0) < 1e-6);
}

TEST_CASE("Shift: the vehicle goes only onto ground that it knows well enough", "[shift]")
{
  Drive drive{ params(), map_of({}, nowhere, 0.3) };
  drive.to(119.0);
  CHECK(drive.most_beside(0.0, 119.0) < 1e-6);
}

TEST_CASE("Shift: the vehicle counts what the ground costs on the heading of its path", "[shift]")
{
  // The cells say the same everywhere. Only the way east through the stream costs more.
  const Stream stream{};
  Drive drive{ params(), map_of({ .begin = 0.0, .end = -1.0 }), stream };
  drive.runner.set_heading_surcharge([=](const costmap::Pose& pose) {
    return stream.covers(pose.x, pose.y) and std::cos(pose.yaw) > 0.7 ? 70.0 : 0.0;
  });
  drive.to(60.0);
  CHECK(std::abs(drive.state.y) > 1.0);
}

namespace {
// A straight route east on which the vehicle goes at most `most` to the side.
auto limited_course(double most, std::vector<control::Waypoint> waypoints = { { 0.0, 0.0 }, { 120.0, 0.0 } })
  -> control::Course
{
  control::Course course{ waypoints, control::PathClosure::open, profile() };
  course.set_most_offset(most);
  return course;
}
}// namespace

TEST_CASE("Shift: a route can set less than the vehicle allows", "[shift]")
{
  Drive free{ params(), map_of({}) };
  free.to(100.0);
  Drive limited{ params(), map_of({}) };
  limited.runner.follow_course(limited_course(1.4));
  limited.to(100.0);

  CHECK(free.most_beside(0.0, 100.0) > 1.5);
  CHECK(limited.most_beside(0.0, 100.0) <= 1.4 + 0.05);
}

TEST_CASE("Shift: a route with a limit of zero keeps the vehicle on it", "[shift]")
{
  Drive drive{ params(), map_of({}) };
  drive.runner.follow_course(limited_course(0.0));
  drive.to(100.0);
  CHECK(drive.most_beside(0.0, 100.0) < 0.01);
}

TEST_CASE("Shift: a route cannot set more than the vehicle allows", "[shift]")
{
  const control::GuidanceRunner runner{ params() };
  CHECK(runner.corridor_of(limited_course(50.0)) == Approx(most_offset));
  CHECK(runner.corridor_of(limited_course(1.0)) == Approx(1.0));
}

TEST_CASE("Shift: without the switch a route has no corridor", "[shift]")
{
  const control::GuidanceRunner runner{ params(false) };
  CHECK(runner.corridor_of(limited_course(1.0)) == Approx(0.0));
}

TEST_CASE("Shift: waypoints that come after a route with a limit keep the limit", "[shift]")
{
  Drive drive{ params(), map_of({}) };
  drive.runner.follow_course(limited_course(0.5));
  drive.to(10.0);
  drive.runner.append_waypoints({ { 160.0, 0.0 } });
  CHECK(drive.runner.mission()->course().most_offset() == 0.5);
}

TEST_CASE("Shift: a place on the route is on the course beside it", "[shift]")
{
  Drive drive{ params(), map_of({}) };
  drive.to(55.0);
  REQUIRE(drive.runner.course_beside() != nullptr);
  const auto place = drive.runner.place_on_route(60.0);
  CHECK(place.x == Approx(60.0).margin(0.1));
  CHECK(std::abs(place.y) > 1.0);
}

TEST_CASE("Shift: the vehicle takes the side without lethal ground", "[shift]")
{
  for (const double side : { 1.0, -1.0 }) {
    CAPTURE(side);
    Drive drive{ params(), map_of({}, [=](costmap::Point center) {
      return center.x > 39.0 and center.x < 45.0 and side * center.y > 2.0;
    }) };
    drive.to(119.0);
    REQUIRE(drive.state.x >= 119.0);
    CHECK(drive.least_beside(45.0, 75.0) >= 1.5);
    CHECK(std::ranges::all_of(drive.trace, [&](const auto& passed) { return side * passed.y < 0.01; }));
  }
}

TEST_CASE("Shift: lethal ground on the path stops the vehicle as without a shift", "[shift]")
{
  Drive drive{ params(), map_of({ .begin = 200.0, .end = 201.0 }, [](costmap::Point center) {
    return std::abs(center.x - 60.0) < 1.0 and std::abs(center.y) < 1.5;
  }) };
  for (int i = 0; i < 400; ++i) { drive.step(); }
  CHECK(drive.most_beside(0.0, 119.0) < 1e-6);
  CHECK(drive.state.x < 58.0);
  CHECK(drive.runner.status().held_short);
}

TEST_CASE("Shift: lethal ground that shows up beside the path stops the vehicle or sends it back", "[shift]")
{
  auto rock_x = std::make_shared<double>(1000.0);
  auto map = map_of({}, [=](costmap::Point center) { return std::abs(center.x - *rock_x) < 1.0 and std::abs(center.y) > 1.6; });
  Drive drive{ params(), map };
  drive.to(50.0);
  REQUIRE(std::abs(drive.state.y) >= 1.5);
  *rock_x = 66.0;
  map->rebuild();
  for (int i = 0; i < 600; ++i) { drive.step(); }

  for (const auto& passed : drive.trace) {
    const bool at_rock = passed.x > 64.0 and passed.x < 68.0;
    if (at_rock) { CHECK(std::abs(passed.y) < 0.6); }
  }
}

TEST_CASE("Shift: at a required waypoint the vehicle passes within the tolerance, beside a suggested one it does not have to",
  "[shift]")
{
  for (const auto kind : { control::WaypointKind::required, control::WaypointKind::suggested }) {
    CAPTURE(static_cast<int>(kind));
    Drive drive{ params(), map_of({}), {}, { { 0.0, 0.0 }, { 60.0, 0.0, kind }, { 120.0, 0.0 } } };
    drive.to(119.0);
    const auto& log = drive.runner.status().waypoint_log;
    REQUIRE(log.size() >= 2);
    CHECK(log[1].record.within_tolerance == (kind == control::WaypointKind::required));
  }
}

TEST_CASE("Shift: the vehicle keeps clear of a zone beside its path", "[shift]")
{
  Drive drive{ params(), map_of({}) };
  drive.runner.set_zones({ { "pond", costmap::ZoneKind::keep_out, { { 50.0, 1.2 }, { 70.0, 1.2 }, { 70.0, 9.0 }, { 50.0, 9.0 } } } },
    two_meter_square);
  drive.to(119.0);
  REQUIRE(drive.state.x >= 119.0);
  CHECK(std::ranges::all_of(drive.trace, [](const auto& passed) { return passed.y < 0.01; }));
  CHECK(drive.least_beside(45.0, 75.0) >= 1.5);
}

TEST_CASE("Shift: the path error counts from the shifted path, and the progress along the route", "[shift]")
{
  Drive drive{ params(), map_of({}) };
  drive.to(60.0);
  const auto& status = drive.runner.status();
  CHECK(std::abs(status.shift) >= 1.5);
  CHECK(std::abs(status.lateral_error) < 0.1);
  CHECK(status.progress == Approx(drive.trace[drive.trace.size() - 2].x).margin(0.05));
}

TEST_CASE("Shift: a stop for park beside the path is a stop beside the path", "[shift]")
{
  Drive drive{ params(), map_of({}) };
  drive.to(55.0);
  const double beside = drive.state.y;
  REQUIRE(std::abs(beside) >= 1.5);
  drive.runner.set_gear(control::Gear::park);
  for (int i = 0; i < 100; ++i) { drive.step(); }
  CHECK(drive.state.speed == Approx(0.0).margin(1e-6));
  CHECK(drive.state.y == Approx(beside).margin(0.3));
  drive.runner.set_gear(control::Gear::drive);
  drive.to(119.0);
  CHECK(drive.state.x >= 119.0);
}

TEST_CASE("Shift: a vehicle that slides back beside its path goes on, or goes back to its path", "[shift]")
{
  for (const bool enabled : { true, false }) {
    for (double slides_at = 28.0; slides_at < 45.0; slides_at += 1.5) {
      CAPTURE(enabled, slides_at);
      Drive drive{ params(), map_of({}) };
      drive.to(slides_at);
      drive.state.x -= 4.0;
      drive.runner.set_params(params(enabled));
      drive.to(119.0);
      CHECK(drive.state.x >= 119.0);
      if (enabled) { CHECK(drive.least_beside(48.0, 77.0) >= 1.4); }
    }
  }
}

TEST_CASE("Shift: the vehicle goes back to its path when the switch goes off", "[shift]")
{
  Drive drive{ params(), map_of({}) };
  drive.to(55.0);
  drive.runner.set_params(params(false));
  drive.to(90.0);
  CHECK(drive.most_beside(75.0, 90.0) < 0.05);
}

TEST_CASE("Shift: the wait for a new route counts along the route", "[shift]")
{
  Drive drive{ params(), map_of({}) };
  drive.to(55.0);
  const auto place = drive.runner.waiting_place();
  REQUIRE(place);
  CHECK(place->distance == Approx(place->vehicle.x).margin(0.1));
  CHECK(std::abs(place->vehicle.y) >= 1.0);
  drive.runner.wait_at(place->distance + 5.0);
  for (int i = 0; i < 200; ++i) { drive.step(); }
  CHECK(drive.state.x == Approx(place->distance + 5.0).margin(1.0));
}

TEST_CASE("Shift: on a closed course the vehicle shifts over the seam", "[shift]")
{
  // A stream across the start of a square loop with round corners.
  const Stream stream{ .begin = -20.0, .end = 20.0 };
  Drive drive{ params(), map_of(stream), stream };
  std::vector<control::Waypoint> loop;
  for (const auto& [x, y] : std::vector<std::pair<double, double>>{
         { 0, 0 }, { 30, 0 }, { 60, 0 }, { 75, 15 }, { 60, 30 }, { 0, 30 }, { -60, 30 }, { -75, 15 }, { -60, 0 }, { -30, 0 } }) {
    loop.push_back({ x, y, control::WaypointKind::suggested });
  }
  drive.runner.follow_waypoints(loop, control::PathClosure::closed, profile());
  while (drive.runner.status().laps < 2 and drive.time < 400.0) { drive.step(); }

  REQUIRE(drive.runner.status().laps == 2);
  for (std::size_t i = drive.trace.size() / 2; i < drive.trace.size(); ++i) {
    const auto& passed = drive.trace[i];
    if (passed.y < 10.0 and std::abs(passed.x) < 17.0) { CHECK(std::abs(passed.y) >= 1.4); }
    CHECK(std::abs(std::remainder(passed.yaw - drive.trace[i - 1].yaw, 2.0 * std::numbers::pi)) < 0.12);
  }
}
