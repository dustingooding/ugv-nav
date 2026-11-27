#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <vector>

#include "control/speed_profile.hpp"

using Catch::Approx;

namespace {
const control::SpeedProfileParams params{
  .cruise_speed = 8.0, .max_lateral_acceleration = 2.0, .max_acceleration = 1.5, .max_deceleration = 2.0
};

auto sharp_turn_path() -> control::Path
{
  const std::vector<control::Waypoint> waypoints{ { 0, 0 }, { 40, 0 }, { 50, 10 }, { 50, 50 } };
  return control::Path::through_waypoints(waypoints, control::PathClosure::open);
}
}// namespace

TEST_CASE("Profiled speed never exceeds the cruise speed", "[speed_profile]")
{
  const auto speeds = control::compute_speed_profile(sharp_turn_path(), params);

  for (const double speed : speeds) { CHECK(speed <= Approx(params.cruise_speed)); }
}

TEST_CASE("Profiled lateral acceleration stays within the limit", "[speed_profile]")
{
  const auto path = sharp_turn_path();
  const auto speeds = control::compute_speed_profile(path, params);
  const auto points = path.points();
  REQUIRE(speeds.size() == points.size());

  for (std::size_t i = 0; i < speeds.size(); ++i) {
    CHECK(speeds[i] * speeds[i] * std::abs(points[i].curvature) <= Approx(params.max_lateral_acceleration));
  }
}

TEST_CASE("An open path profile comes to rest at the final waypoint", "[speed_profile]")
{
  CHECK(control::compute_speed_profile(sharp_turn_path(), params).back() == Approx(0.0).margin(1e-9));
}

TEST_CASE("Profiled deceleration respects the braking limit", "[speed_profile]")
{
  const auto path = sharp_turn_path();
  const auto speeds = control::compute_speed_profile(path, params);
  const auto points = path.points();

  for (std::size_t i = 1; i < speeds.size(); ++i) {
    const double ds = points[i].distance - points[i - 1].distance;
    const double deceleration = (speeds[i - 1] * speeds[i - 1] - speeds[i] * speeds[i]) / (2.0 * ds);
    CHECK(deceleration <= Approx(params.max_deceleration).margin(1e-6));
  }
}

TEST_CASE("A closed loop profile never needs to stop", "[speed_profile]")
{
  const std::vector<control::Waypoint> square{ { 0, 0 }, { 30, 0 }, { 30, 30 }, { 0, 30 } };
  const auto speeds = control::compute_speed_profile(control::Path::through_waypoints(square, control::PathClosure::closed), params);

  for (const double speed : speeds) { CHECK(speed > 1.0); }
}

namespace {
auto straight_east(double length) -> control::Path
{
  const std::vector<control::Waypoint> waypoints{ { 0, 0 }, { length / 2.0, 0 }, { length, 0 } };
  return control::Path::through_waypoints(waypoints, control::PathClosure::open);
}

auto with_ground(control::Terrain terrain) -> control::SpeedProfileParams
{
  auto grade_aware = params;
  grade_aware.ground = control::GroundCapability{ .terrain = std::move(terrain),
    .body = { .mass = 1000.0, .rolling_resistance = 0.0, .drag_area = 0.0, .traction_coefficient = 0.9, .max_drive_power = 1e9 },
    .limits = { .max_acceleration = 2.0, .max_deceleration = 4.0, .max_speed = 20.0 } };
  return grade_aware;
}

auto speed_at_distance(const control::Path& path, const std::vector<double>& speeds, double distance) -> double
{
  return speeds[static_cast<std::size_t>(distance / path.spacing())];
}
}// namespace

TEST_CASE("Grade-aware profile: on flat ground it matches the flat profile", "[speed_profile][terrain]")
{
  const auto path = sharp_turn_path();

  CHECK(control::compute_speed_profile(path, with_ground({})) == control::compute_speed_profile(path, params));
}

TEST_CASE("Grade-aware profile: uphill, speed builds only as fast as the drive overcomes the grade", "[speed_profile][terrain]")
{
  // The sharp turn slows the vehicle; the straight after it heads north, up a 10% grade.
  const auto path = sharp_turn_path();
  const auto flat = control::compute_speed_profile(path, with_ground({}));
  const auto uphill = control::compute_speed_profile(path, with_ground({ .grade_north = 0.1 }));

  const auto points = path.points();
  const auto on_straight = std::ranges::find_if(points, [](const control::PathPoint& point) { return point.y >= 25.0; });
  const auto index = static_cast<std::size_t>(std::distance(points.begin(), on_straight));

  CHECK(uphill[index] < flat[index] - 0.2);
  CHECK(uphill[index] > 0.0);
}

TEST_CASE("Grade-aware profile: a slope beyond the drive capability brings the planned speed to zero",
  "[speed_profile][terrain]")
{
  const auto path = straight_east(200.0);
  // 4 m/s² drive is not enough on a 60% grade (gravity component ~5 m/s²).
  const auto graded = control::compute_speed_profile(path, with_ground({ .grade_east = 0.6 }));

  CHECK(speed_at_distance(path, graded, 100.0) == Approx(0.0).margin(1e-9));
}

TEST_CASE("Grade-aware profile: braking for the end of a downhill course starts earlier", "[speed_profile][terrain]")
{
  const auto path = straight_east(200.0);
  const auto flat = control::compute_speed_profile(path, with_ground({}));
  const auto downhill = control::compute_speed_profile(path, with_ground({ .grade_east = -0.3 }));

  CHECK(speed_at_distance(path, downhill, 190.0) < speed_at_distance(path, flat, 190.0));
}
