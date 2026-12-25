#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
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
