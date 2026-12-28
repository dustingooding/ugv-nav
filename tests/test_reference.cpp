#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <numbers>
#include <utility>
#include <vector>

#include "control/reference.hpp"

using Catch::Approx;

namespace {
const control::SpeedProfileParams profile{
  .cruise_speed = 5.0, .max_lateral_acceleration = 2.0, .max_acceleration = 1.5, .max_deceleration = 2.0
};

auto straight_course() -> control::Course
{
  return control::Course{ std::vector<control::Waypoint>{ { 0, 0 }, { 50, 0 } }, control::PathClosure::open, profile };
}

auto square_course() -> control::Course
{
  return control::Course{ std::vector<control::Waypoint>{ { 0, 0 }, { 30, 0 }, { 30, 30 }, { 0, 30 } }, control::PathClosure::closed, profile };
}
}// namespace

TEST_CASE("A heading reference holds the commanded heading and speed without tracking position", "[reference]")
{
  const control::VehicleState vehicle{ .x = 3.0, .y = 4.0, .yaw = 0.0, .speed = 2.0 };
  const control::HeadingSpeedCommand command{ .heading = std::numbers::pi / 2.0, .speed = 6.0 };

  const auto reference = control::make_heading_reference(vehicle, command, 10, 0.1);

  REQUIRE(reference.points.size() == 11);
  CHECK(reference.tracking == control::TrackingMode::heading_speed);
  for (const auto& point : reference.points) {
    CHECK(point.yaw == Approx(command.heading));
    CHECK(point.speed == Approx(command.speed));
    CHECK(point.curvature == Approx(0.0));
  }
}

TEST_CASE("Course reference points advance by profiled speed times step", "[reference]")
{
  const auto reference = straight_course().reference_from(0.0, 20, 0.1);

  REQUIRE(reference.points.size() == 21);
  CHECK(reference.tracking == control::TrackingMode::position);
  for (std::size_t k = 1; k < reference.points.size(); ++k) {
    const auto& previous = reference.points[k - 1];
    CHECK(reference.points[k].x - previous.x == Approx(previous.speed * 0.1).margin(1e-3));
  }
}

TEST_CASE("A course reference near the end of an open course stops at the final waypoint", "[reference]")
{
  const auto reference = straight_course().reference_from(49.5, 20, 0.1);

  for (const auto& point : reference.points) { CHECK(point.x <= Approx(50.0)); }
  CHECK(reference.points.back().speed < 1.0);
}

TEST_CASE("Waypoint distances increase along a closed course", "[reference]")
{
  const auto course = square_course();
  const auto& distances = course.waypoint_distances();

  REQUIRE(distances.size() == 4);
  for (std::size_t i = 1; i < distances.size(); ++i) { CHECK(distances[i] > distances[i - 1]); }
}

TEST_CASE("A closed course reference continues across the seam without jumping", "[reference]")
{
  const auto course = square_course();
  const auto reference = course.reference_from(course.path().length() - 0.5, 20, 0.1);

  CHECK(reference.points.back().x > 1.0);
  for (std::size_t k = 1; k < reference.points.size(); ++k) {
    const auto& a = reference.points[k - 1];
    const auto& b = reference.points[k];
    CHECK(std::hypot(b.x - a.x, b.y - a.y) <= Approx(a.speed * 0.1).margin(1e-3));
  }
}

TEST_CASE("Waypoint distances follow travel order on a self-crossing figure eight", "[reference]")
{
  // Waypoints 0 and 8 are at the same crossing point.
  std::vector<control::Waypoint> figure_eight;
  for (int i = 0; i < 16; ++i) {
    const double t = 2.0 * std::numbers::pi * i / 16;
    figure_eight.push_back({ .x = 40.0 * std::sin(t), .y = 40.0 * std::sin(t) * std::cos(t) });
  }
  const control::Course course{ figure_eight, control::PathClosure::closed, profile };
  const auto& distances = course.waypoint_distances();

  REQUIRE(distances.size() == figure_eight.size());
  for (std::size_t i = 1; i < distances.size(); ++i) { CHECK(distances[i] > distances[i - 1]); }
}

TEST_CASE("Course reference ramps up from the measured speed instead of jumping to the profile", "[reference]")
{
  const auto course = straight_course();

  const auto reference = course.reference_from(0.0, 20, 0.1, { .measured_speed = 0.0 });

  const double acceleration_cap = course.profile().max_acceleration;
  CHECK(reference.points.front().speed == Approx(0.0));
  for (std::size_t k = 1; k < reference.points.size(); ++k) {
    CHECK(reference.points[k].speed - reference.points[k - 1].speed <= Approx(acceleration_cap * 0.1));
    CHECK(reference.points[k].speed > 0.0);
  }
}

TEST_CASE("Course reference never exceeds the profile when the vehicle is faster than planned", "[reference]")
{
  const auto course = straight_course();
  const double planned = course.speed_at(10.0);

  const auto reference = course.reference_from(10.0, 5, 0.1, { .measured_speed = planned + 3.0 });

  CHECK(reference.points.front().speed == Approx(planned));
}

TEST_CASE("A speed scale lowers the profiled speed the reference ramps toward, not the measured speed it starts from",
  "[reference]")
{
  const auto course = straight_course();
  constexpr double scale = 0.25;

  const auto from_rest = course.reference_from(10.0, 40, 0.1, { .measured_speed = 0.0, .speed_scale = scale });
  const auto from_speed = course.reference_from(10.0, 40, 0.1, { .measured_speed = 2.0, .speed_scale = scale });

  CHECK(from_rest.points.front().speed == Approx(0.0));
  CHECK(from_rest.points.back().speed == Approx(scale * profile.cruise_speed));
  CHECK(from_speed.points.front().speed == Approx(scale * profile.cruise_speed));
}

namespace {
auto ground_profile() -> control::SpeedProfileParams
{
  return { .cruise_speed = 10.0,
    .max_lateral_acceleration = 4.0,
    .max_acceleration = 2.0,
    .max_deceleration = 5.0,
    .ground = control::GroundCapability{ .terrain = {},
      .body = { .rolling_resistance = 0.0, .drag_area = 0.0 },
      .limits = { .max_acceleration = 3.0, .max_deceleration = 6.0, .max_speed = 20.0 } } };
}
}// namespace

TEST_CASE("A course reference brakes for the end of the path within the grip the vehicle has learned", "[reference]")
{
  // 20 m from the end of the path. The profile, planned for dry ground, still cruises. With braking at the grip margin
  // of a learned 1 m/s², the reference must already slow.
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 50, 0 } }, control::PathClosure::open, ground_profile() };
  constexpr double learned_grip = 1.0;
  const double margin = course.profile().ground->grip_margin;

  const auto planned = course.reference_from(30.0, 10, 0.1);
  const auto cautious = course.reference_from(30.0, 10, 0.1, { .learned_grip = learned_grip });

  CHECK(planned.points.front().speed == Approx(10.0));
  CHECK(cautious.points.front().speed <= Approx(std::sqrt(2.0 * margin * learned_grip * 20.0)).epsilon(0.02));
}

TEST_CASE("With time to swing the drive to the brakes, the replan on a learned grip plans speed up to the end of the path",
  "[reference]")
{
  // The rest at the end of the path is where the braking for the end stops. The plan does not come to rest before it,
  // so a vehicle that stands short of the end moves on to it.
  auto profile = ground_profile();
  profile.drive_swing_rate = 2.5;
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 50, 0 } }, control::PathClosure::open, profile };

  for (const double left : { 2.0, 1.0, 0.6, 0.45, 0.15 }) {
    CAPTURE(left);
    const auto planned = course.reference_from(50.0 - left, 10, 0.1);
    const auto replanned = course.reference_from(50.0 - left, 10, 0.1, { .learned_grip = 9.0 });
    CHECK(replanned.points.front().speed > 0.0);
    CHECK(replanned.points.front().speed == Approx(planned.points.front().speed).epsilon(0.1));
  }
}

TEST_CASE("A course reference looks far enough ahead to brake on a descent within the grip the vehicle has learned",
  "[reference]")
{
  // Down a 10% grade, gravity takes most of the braking that a learned 1.5 m/s² of grip allows. Thus a stop from cruise
  // takes much longer than on level ground. 100 m from the end of the path, the reference must already slow.
  auto profile = ground_profile();
  profile.ground->terrain = control::Terrain{ .grade_east = -0.1 };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 200, 0 } }, control::PathClosure::open, profile };
  constexpr double learned_grip = 1.5;
  const double margin = course.profile().ground->grip_margin;
  const double braking = margin * learned_grip - control::standard_gravity * std::sin(std::atan(0.1));

  const auto reference = course.reference_from(100.0, 10, 0.1, { .measured_speed = 10.0, .learned_grip = learned_grip });

  CHECK(reference.points.front().speed <= Approx(std::sqrt(2.0 * braking * 100.0)).epsilon(0.03));
}

TEST_CASE("A course reference corners within the grip the vehicle has learned", "[reference]")
{
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 30, 0 }, { 30, 30 }, { 0, 30 } },
    control::PathClosure::closed,
    ground_profile() };
  constexpr double learned_grip = 1.0;
  const double margin = course.profile().ground->grip_margin;

  const auto reference = course.reference_from(20.0, 60, 0.1, { .learned_grip = learned_grip });

  for (const auto& point : reference.points) {
    if (std::abs(point.curvature) > 1e-3) {
      CHECK(point.speed * point.speed * std::abs(point.curvature) <= Approx(margin * learned_grip).epsilon(0.05));
    }
  }
}

TEST_CASE("A course judged within a learned grip lower than its map shows an impasse that the map grip climbs",
  "[reference][impasse]")
{
  auto ground = ground_profile();
  ground.ground->terrain = control::Terrain{ .grade_east = 0.12 };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 50, 0 } }, control::PathClosure::open, ground };
  REQUIRE_FALSE(course.impasse_from(0.0, {}).has_value());

  const auto impasse = course.impasse_from(10.0, { .grip = 1.0 });

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::climb);
  CHECK(impasse->distance >= 10.0);
}

TEST_CASE("A course judged with a road load that the vehicle felt beyond its map shows an impasse that the map grip "
          "climbs",
  "[reference][impasse]")
{
  // The grip climbs 12% with the map's road load. Mud adds a deceleration of 7 m/s² that the map does not show.
  auto ground = ground_profile();
  ground.ground->terrain = control::Terrain{ .grade_east = 0.12 };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 50, 0 } }, control::PathClosure::open, ground };
  REQUIRE_FALSE(course.impasse_from(10.0, {}).has_value());

  const auto impasse = course.impasse_from(10.0, { .resistance = 7.0 });

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::climb);
}

TEST_CASE("A rejoining reference starts at the vehicle beside its path, facing the vehicle's heading", "[reference]")
{
  const control::Pose vehicle{ .x = 10.0, .y = -6.0, .yaw = 0.6 };

  const auto reference = straight_course().rejoining_reference(vehicle, 10.0, 4.0, 20, 0.1);

  const auto& first = reference.points.front();
  CHECK(first.x == Approx(vehicle.x));
  CHECK(first.y == Approx(vehicle.y));
  CHECK(first.yaw == Approx(vehicle.yaw));
}

TEST_CASE("A rejoining reference joins the path ahead and then follows it", "[reference]")
{
  const control::Pose vehicle{ .x = 5.0, .y = -6.0, .yaw = std::numbers::pi };

  const auto reference = straight_course().rejoining_reference(vehicle, 5.0, 4.0, 200, 0.1);

  const auto& last = reference.points.back();
  CHECK(last.x > 5.0);
  CHECK(last.y == Approx(0.0).margin(1e-6));
  CHECK(std::remainder(last.yaw, 2.0 * std::numbers::pi) == Approx(0.0).margin(1e-6));
}

TEST_CASE("A rejoining reference turns no tighter than the turning radius, and no faster than that turn allows",
  "[reference]")
{
  constexpr double radius = 4.0;
  const control::Pose vehicle{ .x = 5.0, .y = -6.0, .yaw = std::numbers::pi };

  const auto reference = straight_course().rejoining_reference(vehicle, 5.0, radius, 200, 0.1);

  for (const auto& point : reference.points) {
    CHECK(std::abs(point.curvature) <= Approx(1.0 / radius));
    CHECK(point.speed * point.speed * std::abs(point.curvature) <= Approx(profile.max_lateral_acceleration));
  }
}

TEST_CASE("A rejoining reference sets a vehicle at rest facing away from its path moving", "[reference]")
{
  const control::Pose vehicle{ .x = 5.0, .y = -6.0, .yaw = -std::numbers::pi / 2.0 };

  const auto reference =
    straight_course().rejoining_reference(vehicle, 5.0, 4.0, 20, 0.1, { .measured_speed = 0.0 });

  CHECK(reference.points.back().speed > 0.5);
  CHECK(std::hypot(reference.points.back().x - vehicle.x, reference.points.back().y - vehicle.y) > 0.5);
}

TEST_CASE("A course reference never slows faster than the brakes can hold on a descent too steep for them",
  "[reference]")
{
  // Down an 80% grade, gravity pulls harder than the brakes can hold. Thus the vehicle gains speed at any braking. A
  // reference below that speed (here from a lowered speed scale) is reachable only if the vehicle turns off the path,
  // across the slope.
  auto profile = ground_profile();
  profile.ground->terrain = control::Terrain{ .grade_east = -0.8 };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 200, 0 } }, control::PathClosure::open, profile };

  auto full_brakes = profile;
  full_brakes.ground->brake_margin = 1.0;

  const auto reference = course.reference_from(50.0, 20, 0.1, { .measured_speed = 3.0, .speed_scale = 0.15 });

  for (std::size_t k = 0; k + 1 < reference.points.size(); ++k) {
    const auto& point = reference.points[k];
    const control::PathPoint here{ .x = point.x, .y = point.y, .yaw = point.yaw };
    const double unheld = -control::available_deceleration(full_brakes, here, point.speed);
    REQUIRE(unheld > 0.0);
    CHECK(reference.points[k + 1].speed >= Approx(point.speed + unheld * 0.1));
  }
}

TEST_CASE("A course reference replanned within the learned grip never slows faster than the brakes can hold on a "
          "descent too steep for them",
  "[reference]")
{
  // The replan takes the lowered speed scale and the learned grip. Gravity pulls harder than the brakes can hold, so a
  // vehicle at rest on the descent gains speed at any braking. A plan that holds it at rest cannot be met, and a vehicle
  // that stops before such a descent never moves again.
  auto profile = ground_profile();
  profile.ground->terrain = control::Terrain{ .grade_east = -0.8 };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 200, 0 } }, control::PathClosure::open, profile };

  auto full_brakes = profile;
  full_brakes.ground->brake_margin = 1.0;

  const auto reference =
    course.reference_from(50.0, 20, 0.1, { .measured_speed = 0.0, .speed_scale = 0.5, .learned_grip = 6.0 });

  for (std::size_t k = 0; k + 1 < reference.points.size(); ++k) {
    const auto& point = reference.points[k];
    const control::PathPoint here{ .x = point.x, .y = point.y, .yaw = point.yaw };
    const double unheld = -control::available_deceleration(full_brakes, here, point.speed);
    REQUIRE(unheld > 0.0);
    CHECK(reference.points[k + 1].speed >= Approx(point.speed + unheld * 0.1));
  }
}

namespace {
// A descent of 60% to the east up to x = 60 m, then of 120% up to x = 66 m, then level ground. The full brakes (6 m/s²)
// hold the first, which pulls with 5.0 m/s², but their planned share (80%) does not. On the second, gravity pulls with
// 7.5 m/s² and the grip holds about 4.5 m/s². Over its 9.4 m along the slope, the vehicle gains about 56 m²/s² of v²
// at any braking.
auto held_then_unheld_descent() -> control::Terrain
{
  constexpr double steeper_start = 60.0;
  constexpr double level_start = 66.0;
  control::HeightGrid grid{ .origin_x = 0.0, .origin_y = -5.0, .spacing = 1.0, .columns = 201, .rows = 11, .heights = {} };
  for (int row = 0; row < grid.rows; ++row) {
    for (int column = 0; column < grid.columns; ++column) {
      const double x = std::min(static_cast<double>(column), level_start);
      grid.heights.push_back(-0.6 * x - 0.6 * std::max(0.0, x - steeper_start));
    }
  }
  return control::Terrain{ .samples = std::make_shared<const control::HeightGrid>(std::move(grid)) };
}
}// namespace

TEST_CASE("A course reference replanned within the learned grip moves a vehicle at rest on a descent before one too "
          "steep for the brakes",
  "[reference]")
{
  // At the foot of the steeper descent the profile cruises at 10 m/s, and half of it (the lowered speed scale) is
  // lower than gravity takes the vehicle there. The planned braking only holds the speed on the first descent. A plan that brakes for the lowered speed thus stops
  // the vehicle on the first descent, and the vehicle never moves again.
  auto profile = ground_profile();
  profile.ground->terrain = held_then_unheld_descent();
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 200, 0 } }, control::PathClosure::open, profile };

  const auto reference =
    course.reference_from(55.0, 20, 0.1, { .measured_speed = 0.0, .speed_scale = 0.5, .learned_grip = 9.0 });

  CHECK(reference.points.back().speed > 0.5);
}

namespace {
auto with_tightest_turn(control::SpeedProfileParams params, double radius) -> control::SpeedProfileParams
{
  params.min_turning_radius = radius;
  return params;
}

auto curves_within(const control::Path& path, double radius) -> bool
{
  constexpr double rounding = 1e-6;
  return std::ranges::all_of(
    path.points(), [&](const auto& point) { return std::abs(point.curvature) <= 1.0 / radius + rounding; });
}

const std::vector<control::Waypoint> tight_square{ { 0, 0 }, { 30, 0 }, { 30, 30 }, { 0, 30 } };
constexpr double wide_turn = 8.0;
}// namespace

TEST_CASE("A course follows a path that turns no tighter than the vehicle can", "[reference][turning_radius]")
{
  const control::Course course{ tight_square, control::PathClosure::closed, with_tightest_turn(profile, wide_turn) };

  CHECK(curves_within(course.path(), wide_turn));
  CHECK(course.waypoints().size() == tight_square.size());
  CHECK(course.waypoints()[1].x == Approx(tight_square[1].x));
  CHECK(course.waypoints()[1].y == Approx(tight_square[1].y));
}

TEST_CASE("A course reference turns no tighter than the vehicle can", "[reference][turning_radius]")
{
  const control::Course course{ tight_square, control::PathClosure::closed, with_tightest_turn(profile, wide_turn) };
  const auto corner = course.waypoint_distances()[1];

  const auto reference = course.reference_from(corner - 10.0, 40, 0.1);

  for (const auto& point : reference.points) { CHECK(std::abs(point.curvature) <= 1.0 / wide_turn + 1e-6); }
}

TEST_CASE("A course follows a new path when the vehicle's tightest turn changes", "[reference][turning_radius]")
{
  control::Course course{ tight_square, control::PathClosure::closed, profile };
  REQUIRE_FALSE(curves_within(course.path(), wide_turn));

  course.set_speed_profile(with_tightest_turn(profile, wide_turn));

  CHECK(curves_within(course.path(), wide_turn));
}

namespace {
// The largest change of speed per second between consecutive points of a reference.
auto steepest_ramp(const control::ReferenceTrajectory& reference, double dt) -> double
{
  double steepest = 0.0;
  for (std::size_t k = 1; k < reference.points.size(); ++k) {
    steepest = std::max(steepest, (reference.points[k].speed - reference.points[k - 1].speed) / dt);
  }
  return steepest;
}
}// namespace

TEST_CASE("A course reference speeds up from rest within the drive grip margin of the grip the vehicle has learned",
  "[reference][ramp]")
{
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 100, 0 } }, control::PathClosure::open, ground_profile() };
  constexpr double learned_grip = 1.0;
  const double margin = course.profile().ground->drive_grip_margin;

  const auto reference = course.reference_from(0.0, 20, 0.1, { .measured_speed = 0.0, .learned_grip = learned_grip });

  CHECK(steepest_ramp(reference, 0.1) <= Approx(margin * learned_grip).epsilon(0.01));
  CHECK(steepest_ramp(reference, 0.1) == Approx(margin * learned_grip).epsilon(0.01));
}

TEST_CASE("A course reference speeds up from rest within the grip that the pull of a side slope leaves",
  "[reference][ramp]")
{
  // The path runs east across a 5% slope that rises to the north: the tires hold the pull of the slope at right angles
  // to the drive.
  auto profile = ground_profile();
  profile.ground->terrain = control::Terrain{ .grade_north = 0.05 };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 100, 0 } }, control::PathClosure::open, profile };
  constexpr double learned_grip = 1.0;
  const double margin = course.profile().ground->drive_grip_margin;
  const double pull = control::standard_gravity * std::sin(std::atan(0.05));
  const double drive = std::sqrt(margin * learned_grip * margin * learned_grip - pull * pull);

  const auto reference = course.reference_from(0.0, 20, 0.1, { .measured_speed = 0.0, .learned_grip = learned_grip });

  CHECK(steepest_ramp(reference, 0.1) <= Approx(drive).epsilon(0.01));
}

TEST_CASE("A course reference does not speed up down a descent that the brakes hold on the map, whatever the grip the "
          "vehicle has learned",
  "[reference][ramp]")
{
  // Down a 17% grade, gravity pulls harder than a learned 1.25 m/s² of grip can brake. The brakes on the map's ground
  // hold it, so the reference stays at the planned 4 m/s.
  auto profile = ground_profile();
  profile.cruise_speed = 4.0;
  profile.ground->terrain = control::Terrain{ .grade_east = -0.17 };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 200, 0 } }, control::PathClosure::open, profile };

  const auto reference = course.reference_from(50.0, 20, 0.1, { .measured_speed = 4.0, .learned_grip = 1.25 });

  for (const auto& point : reference.points) { CHECK(point.speed <= Approx(4.0)); }
}

namespace {
// The largest drop of speed from one reference point to the next, as a deceleration [m/s²].
auto hardest_braking(const control::ReferenceTrajectory& reference, double dt) -> double
{
  double hardest = 0.0;
  for (std::size_t k = 0; k + 1 < reference.points.size(); ++k) {
    hardest = std::max(hardest, (reference.points[k].speed - reference.points[k + 1].speed) / dt);
  }
  return hardest;
}
}// namespace

TEST_CASE("A comfortable stop along a course slows at the comfort deceleration until it stands", "[reference][stop]")
{
  const auto course = straight_course();

  const auto reference = course.stopping_reference(
    10.0, 40, 0.1, { .measured_speed = 4.0 }, control::StopKind::comfortable);

  REQUIRE(reference.tracking == control::TrackingMode::position);
  CHECK(reference.points.front().speed == Approx(4.0));
  CHECK(reference.points.front().x == Approx(10.0).margin(0.01));
  CHECK(hardest_braking(reference, 0.1) == Approx(profile.max_deceleration).epsilon(0.01));
  CHECK(reference.points.back().speed == Approx(0.0));
  CHECK(reference.points.back().x == Approx(10.0 + 4.0 * 4.0 / (2.0 * profile.max_deceleration)).margin(0.25));
  for (const auto& point : reference.points) { CHECK(point.y == Approx(0.0).margin(1e-6)); }
}

TEST_CASE("A stop along a course never asks for more speed than the plan", "[reference][stop]")
{
  // 5 m from the end of the path, the plan already brakes below the measured speed.
  const auto course = straight_course();

  const auto planned = course.reference_from(45.0, 30, 0.1);
  const auto stop = course.stopping_reference(45.0, 30, 0.1, { .measured_speed = 5.0 }, control::StopKind::comfortable);

  CHECK(stop.points.front().speed <= Approx(planned.points.front().speed));
  CHECK(stop.points.back().x <= Approx(50.0));
}

TEST_CASE("An urgent stop brakes within the drive grip margin of the learned grip, harder than a comfortable stop",
  "[reference][stop]")
{
  // Flat ground with no road load, brakes of 6 m/s² and a learned grip of 4 m/s². A comfortable stop keeps the grip
  // margin of the plan; an urgent stop uses the drive grip margin and all of the brakes.
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 100, 0 } }, control::PathClosure::open, ground_profile() };
  constexpr double learned_grip = 4.0;
  const auto& ground = *course.profile().ground;
  const control::VehicleCondition condition{ .measured_speed = 8.0, .learned_grip = learned_grip };

  const auto comfortable = course.stopping_reference(10.0, 20, 0.1, condition, control::StopKind::comfortable);
  const auto urgent = course.stopping_reference(10.0, 20, 0.1, condition, control::StopKind::urgent);

  CHECK(hardest_braking(comfortable, 0.1) == Approx(ground.grip_margin * learned_grip).epsilon(0.01));
  CHECK(hardest_braking(urgent, 0.1) == Approx(ground.drive_grip_margin * learned_grip).epsilon(0.01));
}

TEST_CASE("An urgent stop brakes with all of the brakes when the grip allows it", "[reference][stop]")
{
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 100, 0 } }, control::PathClosure::open, ground_profile() };
  const double brakes = course.profile().ground->limits.max_deceleration;

  const auto urgent = course.stopping_reference(10.0, 20, 0.1, { .measured_speed = 8.0 }, control::StopKind::urgent);

  CHECK(hardest_braking(urgent, 0.1) == Approx(brakes).epsilon(0.01));
}

TEST_CASE("An urgent stop with no map of the ground slows at the comfort deceleration", "[reference][stop]")
{
  const auto course = straight_course();

  const auto urgent = course.stopping_reference(10.0, 20, 0.1, { .measured_speed = 4.0 }, control::StopKind::urgent);

  CHECK(hardest_braking(urgent, 0.1) == Approx(profile.max_deceleration).epsilon(0.01));
}

TEST_CASE("A stop on a descent too steep for the brakes gains speed as gravity forces it", "[reference][stop]")
{
  auto steep = ground_profile();
  steep.ground->terrain = control::Terrain{ .grade_east = -0.8 };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 200, 0 } }, control::PathClosure::open, steep };

  const auto stop = course.stopping_reference(50.0, 20, 0.1, { .measured_speed = 3.0 }, control::StopKind::urgent);

  CHECK(stop.points.back().speed > stop.points.front().speed);
}

TEST_CASE("A comfortable stop on a heading slows at the comfort deceleration along that heading", "[reference][stop]")
{
  const double heading = std::numbers::pi / 2.0;
  const control::VehicleState state{ .x = 3.0, .y = 1.0, .yaw = heading, .speed = 4.0 };

  const auto reference = control::make_heading_stop_reference(
    state, heading, profile, { .measured_speed = state.speed }, control::StopKind::comfortable, 40, 0.1);

  REQUIRE(reference.tracking == control::TrackingMode::heading_speed);
  CHECK(reference.points.front().speed == Approx(4.0));
  CHECK(hardest_braking(reference, 0.1) == Approx(profile.max_deceleration).epsilon(0.01));
  CHECK(reference.points.back().speed == Approx(0.0));
  CHECK(reference.points.back().x == Approx(3.0).margin(1e-6));
  CHECK(reference.points.back().y == Approx(1.0 + 4.0).margin(0.25));
  for (const auto& point : reference.points) { CHECK(point.yaw == Approx(heading)); }
}

TEST_CASE("A hold reference asks the controller to hold the vehicle at zero speed where it stands", "[reference][stop]")
{
  const control::VehicleState state{ .x = 3.0, .y = 1.0, .yaw = 0.4, .speed = 0.05 };

  const auto reference = control::make_hold_reference(state, 0.3, 10);

  REQUIRE(reference.tracking == control::TrackingMode::hold);
  REQUIRE(reference.points.size() == 11);
  for (const auto& point : reference.points) {
    CHECK(point.x == Approx(3.0));
    CHECK(point.y == Approx(1.0));
    CHECK(point.yaw == Approx(0.3));
    CHECK(point.speed == 0.0);
  }
}

namespace {
auto long_straight_course() -> control::Course
{
  return control::Course{ std::vector<control::Waypoint>{ { 0, 0 }, { 100, 0 } }, control::PathClosure::open, profile };
}
}// namespace

TEST_CASE("A stop point brings the reference to rest before it, within the planned braking", "[reference][stop_at]")
{
  const auto reference = long_straight_course().reference_from(
    0.0, 200, 0.1, { .measured_speed = profile.cruise_speed, .stop_at = 40.0 });

  CHECK(reference.points.back().speed == Approx(0.0).margin(1e-6));
  for (const auto& point : reference.points) { CHECK(point.x <= 40.0 + 1e-6); }
  // From cruise (5 m/s) at 2 m/s², the stop needs 6.25 m: the reference keeps cruise speed until then.
  CHECK(reference.points[50].speed == Approx(profile.cruise_speed));
}

TEST_CASE("A stop point closer than the braking distance makes the reference brake at once", "[reference][stop_at]")
{
  const auto reference = long_straight_course().reference_from(
    10.0, 50, 0.1, { .measured_speed = profile.cruise_speed, .stop_at = 13.0 });

  CHECK(reference.points[1].speed < profile.cruise_speed - 1.0);
  for (const auto& point : reference.points) { CHECK(point.x <= 13.0 + 1e-6); }
}

TEST_CASE("A vehicle at its stop point is held at rest", "[reference][stop_at]")
{
  const auto reference =
    long_straight_course().reference_from(40.0, 20, 0.1, { .measured_speed = 0.0, .stop_at = 40.0 });

  for (const auto& point : reference.points) { CHECK(point.speed == Approx(0.0).margin(1e-9)); }
}

TEST_CASE("The plan takes the learned grip and resistance, and no resistance where the ground is easier than the model",
  "[reference]")
{
  const auto heavy = control::learned_ground({ .grip = 3.5, .resistance = 0.4 });
  const auto easy = control::learned_ground({ .grip = 3.5, .resistance = -0.4 });

  CHECK(heavy.grip == 3.5);
  CHECK(heavy.resistance == 0.4);
  CHECK(easy.resistance == 0.0);
}

namespace {
// Ground of one surface wherever `covers` holds, as the vehicle found it by a source of `kind`.
auto found_where(std::function<bool(double x, double y)> covers,
  control::SurfaceCondition surface,
  costmap::GroundSourceKind kind) -> control::FoundGround
{
  auto ground = std::make_shared<costmap::GroundMap>();
  ground->set_source(
    "found",
    [covers = std::move(covers), surface](double x, double y) {
      if (not covers(x, y)) { return costmap::GroundSample{}; }
      return costmap::GroundSample{ .grip = costmap::Estimate{ .value = surface.grip, .confidence = 0.6 },
        .drag = costmap::Estimate{ .value = surface.drag, .confidence = 0.6 } };
    },
    kind);
  return { .ground = std::move(ground) };
}

auto sensed_where(std::function<bool(double x, double y)> covers, control::SurfaceCondition surface) -> control::FoundGround
{
  return found_where(std::move(covers), surface, costmap::GroundSourceKind::sensed);
}

auto learned_everywhere(control::SurfaceCondition surface) -> control::FoundGround
{
  return found_where([](double, double) { return true; }, surface, costmap::GroundSourceKind::learned);
}

auto sensed_everywhere(control::SurfaceCondition surface) -> control::FoundGround
{
  return sensed_where([](double, double) { return true; }, surface);
}

// The part of turning_course() around its turn.
auto around_turn(double x, double y) -> bool { return x > 50.0 and y < 30.0; }

auto straight_course_on_ground() -> control::Course
{
  return control::Course{ std::vector<control::Waypoint>{ { 0, 0 }, { 60, 0 } }, control::PathClosure::open, ground_profile() };
}

// A course that goes east for 60 m and turns north, on a map with `mapped_grip` around the turn.
auto turning_course(double mapped_grip = 1.0) -> control::Course
{
  auto params = ground_profile();
  params.ground->surface.strips.push_back(
    { .points = { { 60.0, 0.0 }, { 60.0, 20.0 } }, .width = 20.0, .edge = 0.01, .grip = mapped_grip });
  return control::Course{
    std::vector<control::Waypoint>{ { 0, 0 }, { 30, 0 }, { 60, 0 }, { 60, 30 }, { 60, 60 } },
    control::PathClosure::open,
    params
  };
}

auto distance_at_corner(const control::Course& course) -> double { return course.waypoint_distances().at(2); }

auto same_speeds(const control::ReferenceTrajectory& a, const control::ReferenceTrajectory& b) -> bool
{
  return std::ranges::equal(a.points, b.points, {}, &control::ReferencePoint::speed, &control::ReferencePoint::speed);
}
}// namespace

TEST_CASE("A course reference slows for a turn on ice that the vehicle sensed and its map does not have",
  "[reference][found_ground]")
{
  const auto course = turning_course();
  const auto iced = turning_course(0.1);
  const double corner = distance_at_corner(course);
  const auto ice = sensed_where(around_turn, { .grip = 0.1 });

  for (const double before : { 0.0, 6.0, 12.0 }) {
    CAPTURE(before);
    const auto dry = course.reference_from(corner - before, 1, 0.1);
    const auto careful = course.reference_from(corner - before, 1, 0.1, { .found_ground = ice });
    const auto mapped = iced.reference_from(corner - before, 1, 0.1);
    CHECK(careful.points.front().speed < 0.8 * dry.points.front().speed);
    CHECK(careful.points.front().speed == Approx(mapped.points.front().speed).epsilon(0.1));
  }
}

TEST_CASE("Ground that the vehicle found as its map has it gives the same course reference", "[reference][found_ground]")
{
  const auto course = turning_course();
  const auto dry = sensed_everywhere({});

  for (double start = 0.0; start < course.path().length(); start += 1.7) {
    CAPTURE(start);
    const auto before = course.reference_from(start, 20, 0.1, { .measured_speed = 4.0, .learned_grip = 9.0 });
    const auto with_found =
      course.reference_from(start, 20, 0.1, { .measured_speed = 4.0, .learned_grip = 9.0, .found_ground = dry });
    CHECK(same_speeds(before, with_found));
  }
}

TEST_CASE("A course reference is faster where the vehicle sensed better ground than its map has",
  "[reference][found_ground]")
{
  const auto iced = turning_course(0.1);
  const auto dry_course = turning_course();
  const auto dry = sensed_everywhere({});
  const double corner = distance_at_corner(iced);

  // Also past the ice of the map, where the speeds of the course still grow from those on the ice.
  for (const double along : { -10.0, 0.0, 20.0, 32.0 }) {
    CAPTURE(along);
    const auto cautious = iced.reference_from(corner + along, 1, 0.1);
    const auto raised = iced.reference_from(corner + along, 1, 0.1, { .found_ground = dry });
    const auto best = dry_course.reference_from(corner + along, 1, 0.1);
    CHECK(raised.points.front().speed > 1.1 * cautious.points.front().speed);
    CHECK(raised.points.front().speed >= Approx(best.points.front().speed).epsilon(0.02));
  }
}

TEST_CASE("The learned grip limits a course reference on better ground that the vehicle sensed",
  "[reference][found_ground]")
{
  const auto iced = turning_course(0.1);
  const auto dry = sensed_everywhere({});
  const double corner = distance_at_corner(iced);
  constexpr double learned_grip = 2.0;

  const auto reference =
    iced.reference_from(corner, 1, 0.1, { .learned_grip = learned_grip, .found_ground = dry });

  const auto& at_corner = reference.points.front();
  CHECK(at_corner.speed * at_corner.speed * std::abs(at_corner.curvature)
        <= Approx(iced.profile().ground->grip_margin * learned_grip).epsilon(0.01));
}

TEST_CASE("The speed scale also lowers a course reference that better ground raised", "[reference][found_ground]")
{
  const auto iced = turning_course(0.1);
  const auto dry = sensed_everywhere({});
  const double corner = distance_at_corner(iced);

  const auto full = iced.reference_from(corner, 1, 0.1, { .found_ground = dry });
  const auto scaled = iced.reference_from(corner, 1, 0.1, { .speed_scale = 0.5, .found_ground = dry });

  CHECK(scaled.points.front().speed == Approx(0.5 * full.points.front().speed));
}

TEST_CASE("The shares of the found ground set how far it moves the plan to each side", "[reference][found_ground]")
{
  const auto course = turning_course();
  const auto iced = turning_course(0.1);
  const double corner = distance_at_corner(course);
  auto worse = sensed_where(around_turn, { .grip = 0.1 });
  auto better = sensed_everywhere({});
  const auto speed = [&](const control::Course& on, const control::FoundGround& found) {
    return on.reference_from(corner, 1, 0.1, { .learned_grip = 9.0, .found_ground = found }).points.front().speed;
  };
  const double dry_speed = course.reference_from(corner, 1, 0.1, { .learned_grip = 9.0 }).points.front().speed;
  const double ice_speed = iced.reference_from(corner, 1, 0.1, { .learned_grip = 9.0 }).points.front().speed;

  worse.worse_share = 0.0;
  better.better_share = 0.0;
  CHECK(speed(course, worse) == Approx(dry_speed));
  CHECK(speed(iced, better) == Approx(ice_speed));

  worse.worse_share = 0.5;
  better.better_share = 0.5;
  CHECK(speed(course, worse) < dry_speed);
  CHECK(speed(course, worse) > ice_speed);
  CHECK(speed(iced, better) < dry_speed);
  CHECK(speed(iced, better) > ice_speed);
}

TEST_CASE("Found ground counts at its place in the frame that it is in", "[reference][found_ground]")
{
  const auto course = turning_course();
  const double corner = distance_at_corner(course);
  auto ice = sensed_where([](double x, double y) { return around_turn(x - 1000.0, y); }, { .grip = 0.1 });
  const double dry = course.reference_from(corner, 1, 0.1).points.front().speed;
  CHECK(course.reference_from(corner, 1, 0.1, { .found_ground = ice }).points.front().speed == Approx(dry));

  ice.from_map = control::FrameTransform{ .translation = { 1000.0, 0.0 } };

  CHECK(course.reference_from(corner, 1, 0.1, { .found_ground = ice }).points.front().speed < 0.8 * dry);
}

TEST_CASE("A vehicle that sensed ice before a stop needs to brake for it earlier", "[reference][found_ground]")
{
  const auto course = straight_course_on_ground();
  const auto ice = sensed_everywhere({ .grip = 0.1 });
  const control::VehicleCondition on_map{ .measured_speed = 8.0, .stop_at = 40.0 };
  auto on_ice = on_map;
  on_ice.found_ground = ice;

  CHECK(course.stops_in_time(20.0, on_map));
  CHECK_FALSE(course.stops_in_time(20.0, on_ice));
}

TEST_CASE("A slightly lower rolling resistance than that of the map does not raise a course reference",
  "[reference][found_ground]")
{
  // The vehicle learns the rolling resistance with some noise. The course still limits the speed after a turn.
  auto params = ground_profile();
  params.ground->body.rolling_resistance = 0.015;
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 30, 0 }, { 30, 30 }, { 30, 90 } },
    control::PathClosure::open,
    params };
  const auto easier = sensed_everywhere({ .drag = 0.85 });

  for (double start = 30.0; start < 50.0; start += 2.0) {
    CAPTURE(start);
    const auto reference = course.reference_from(start, 1, 0.1, { .found_ground = easier });
    CHECK(reference.points.front().speed <= course.speed_at(start) + 1e-9);
  }
}

TEST_CASE("Ground found to roll much easier than the mud of the map raises a course reference", "[reference][found_ground]")
{
  auto params = ground_profile();
  params.ground->body.rolling_resistance = 0.05;
  params.ground->surface = { .grip = 0.5, .drag = 6.0, .patches = {} };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 30, 0 }, { 30, 30 }, { 30, 90 } },
    control::PathClosure::open,
    params };
  const double corner = course.waypoint_distances().at(1);

  const auto reference = course.reference_from(corner, 1, 0.1, { .found_ground = sensed_everywhere({ .grip = 0.5 }) });

  CHECK(reference.points.front().speed > 1.05 * course.speed_at(corner));
}

TEST_CASE("A course reference on better ground than that of the map still comes to rest at the end of the path",
  "[reference][found_ground]")
{
  auto params = ground_profile();
  params.ground->surface = { .grip = 0.1, .drag = 1.0, .patches = {} };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 50, 0 } }, control::PathClosure::open, params };
  const control::VehicleCondition on_dry{ .found_ground = sensed_everywhere({}) };
  const double end = course.path().length();

  for (const double left : { 0.0, 0.01, 0.1, 0.2 }) {
    CAPTURE(left);
    const auto reference = course.reference_from(end - left, 10, 0.1, on_dry);
    CHECK(reference.points.front().speed <= std::sqrt(2.0 * 5.0 * left) + 1e-9);
    CHECK(reference.points.back().speed <= reference.points.front().speed);
  }
  CHECK(course.reference_from(end, 1, 0.1, on_dry).points.front().speed == Approx(0.0).margin(1e-9));
}

TEST_CASE("Ground that the vehicle learned to be worse lowers a course reference", "[reference][found_ground]")
{
  const auto course = turning_course();
  const double corner = distance_at_corner(course);
  const double dry = course.reference_from(corner, 1, 0.1).points.front().speed;

  const auto careful = course.reference_from(corner, 1, 0.1, { .found_ground = learned_everywhere({ .grip = 0.1 }) });

  CHECK(careful.points.front().speed < 0.8 * dry);
}

TEST_CASE("Ground that the vehicle learned to be better raises a course reference only by its share",
  "[reference][found_ground]")
{
  // The tires show the least grip of the ground, with noise, so on ice the learned grip can be more than there is.
  const auto iced = turning_course(0.1);
  const double corner = distance_at_corner(iced);
  const double on_map = iced.reference_from(corner, 1, 0.1).points.front().speed;
  auto better = learned_everywhere({ .grip = 0.5 });
  CHECK(iced.reference_from(corner, 1, 0.1, { .found_ground = better }).points.front().speed == Approx(on_map));

  better.better_learned_share = 1.0;

  CHECK(iced.reference_from(corner, 1, 0.1, { .found_ground = better }).points.front().speed > 1.2 * on_map);
}

namespace {
// The speed that a vehicle at rest on a slope of `grade` gets within 3 s.
auto speed_from_rest_on_slope(double grade, const control::FoundGround& found) -> double
{
  auto params = ground_profile();
  params.ground->terrain = control::Terrain{ .grade_east = grade };
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 60, 0 } }, control::PathClosure::open, params };
  return course.reference_from(20.0, 30, 0.1, { .measured_speed = 0.0, .found_ground = found }).points.back().speed;
}
}// namespace

TEST_CASE("Ground that the vehicle learned to be slick does not hold it at rest on a slope", "[reference][found_ground]")
{
  // One false slide on a climb must not hold the vehicle there for good: at rest, it learns nothing more.
  CHECK(speed_from_rest_on_slope(0.1, learned_everywhere({ .grip = 0.05 })) > 0.5);
  CHECK(speed_from_rest_on_slope(-0.1, learned_everywhere({ .grip = 0.05 })) > 0.5);
}

TEST_CASE("Ground that the vehicle learned to be very sticky does not hold it at rest", "[reference][found_ground]")
{
  auto params = ground_profile();
  params.ground->body.rolling_resistance = 0.05;
  const control::Course course{ std::vector<control::Waypoint>{ { 0, 0 }, { 60, 0 } }, control::PathClosure::open, params };

  const auto reference = course.reference_from(
    20.0, 30, 0.1, { .measured_speed = 0.0, .found_ground = learned_everywhere({ .drag = 30.0 }) });

  CHECK(reference.points.back().speed > 0.5);
}

TEST_CASE("Ice that the vehicle senses on a climb holds it, because it cannot climb it", "[reference][found_ground]")
{
  CHECK(speed_from_rest_on_slope(0.1, sensed_everywhere({ .grip = 0.05 })) == Approx(0.0).margin(1e-6));
}
