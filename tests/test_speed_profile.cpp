#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <ranges>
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
  // The sharp turn slows the vehicle. The straight after it goes north, up a 10% grade.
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
  // 4 m/s² of drive is not enough on a 60% grade (gravity component about 5 m/s²).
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
TEST_CASE("Grade-aware profile: braking leaves a margin of the brakes for the controller's corrections",
  "[speed_profile][terrain]")
{
  // Down a 30% grade, gravity takes most of the 4 m/s² of braking. The plan brakes with only brake_margin of it. Thus a
  // vehicle that is faster than planned still has braking to return to the plan.
  const auto descent = with_ground({ .grade_east = -0.3 });
  const double gravity = control::standard_gravity * std::sin(std::atan(0.3));

  const double planned = control::available_deceleration(descent, control::PathPoint{}, 1.0);

  CHECK(planned == Approx(descent.ground->brake_margin * descent.ground->limits.max_deceleration - gravity));
  CHECK(descent.ground->brake_margin < 1.0);
}

TEST_CASE("Grade-aware profile: a descent only the whole of the brakes can hold is planned at a steady speed",
  "[speed_profile][terrain]")
{
  // Down a 40% grade, gravity takes all but about 0.36 m/s² of the 4 m/s² of braking. That is more than the plan's
  // share of the brakes and less than all of them. The vehicle can hold its speed there, so the plan does not slow or
  // speed up.
  const auto descent = with_ground({ .grade_east = -0.4 });

  CHECK(control::available_deceleration(descent, control::PathPoint{}, 1.0) == Approx(0.0).margin(1e-9));
}

TEST_CASE("Grade-aware profile: a descent beyond the whole of the brakes speeds up by what gravity outpulls them",
  "[speed_profile][terrain]")
{
  const auto descent = with_ground({ .grade_east = -0.6 });
  const double gravity = control::standard_gravity * std::sin(std::atan(0.6));

  const double planned = control::available_deceleration(descent, control::PathPoint{}, 1.0);

  CHECK(planned == Approx(descent.ground->limits.max_deceleration - gravity));
}

TEST_CASE("Grade-aware profile: on a climb, braking is planned to start early enough for the drive to swing to it",
  "[speed_profile][terrain]")
{
  // Up a 10% grade, the drive that holds speed must change to braking for the end of the path. This change takes time
  // at the rate of the controller. Each planned speed must be no faster than the plan (without the change) allows at
  // the point where the vehicle starts to brake.
  const auto path = straight_east(200.0);
  auto swinging = with_ground({ .grade_east = 0.1 });
  swinging.drive_swing_rate = 2.5;
  const auto instant = control::compute_speed_profile(path, with_ground({ .grade_east = 0.1 }));
  const auto planned = control::compute_speed_profile(path, swinging);

  for (const double distance : { 170.0, 180.0, 190.0 }) {
    const double speed = speed_at_distance(path, planned, distance);
    const double holding = control::road_load(swinging.ground->body, speed, 0.1);
    const double swing_time = holding / swinging.drive_swing_rate;
    CHECK(speed <= Approx(speed_at_distance(path, instant, distance + speed * swing_time)).epsilon(0.01));
  }
  CHECK(speed_at_distance(path, planned, 190.0) < speed_at_distance(path, instant, 190.0));
}

TEST_CASE("Grade-aware profile: braking is planned to start early enough for the drive to swing to the braking itself",
  "[speed_profile][terrain]")
{
  // On level ground, holding speed needs no drive here. Braking for the end of the path at the 2 m/s² comfort limit
  // needs the drive to change from zero to that braking.
  const auto path = straight_east(200.0);
  auto swinging = with_ground({});
  swinging.drive_swing_rate = 2.5;
  const auto instant = control::compute_speed_profile(path, with_ground({}));
  const auto planned = control::compute_speed_profile(path, swinging);
  const double swing_time = swinging.max_deceleration / swinging.drive_swing_rate;

  for (const double distance : { 170.0, 180.0, 190.0 }) {
    const double speed = speed_at_distance(path, planned, distance);
    CHECK(speed <= Approx(speed_at_distance(path, instant, distance + speed * swing_time)).epsilon(0.01));
  }
}

namespace {
auto on_surface(control::SurfaceField surface) -> control::SpeedProfileParams
{
  auto surface_aware = with_ground({});
  surface_aware.ground->surface = std::move(surface);
  return surface_aware;
}

auto max_lateral_acceleration(const control::Path& path, const std::vector<double>& speeds) -> double
{
  const auto points = path.points();
  double largest = 0.0;
  for (std::size_t i = 0; i < speeds.size(); ++i) {
    largest = std::max(largest, speeds[i] * speeds[i] * std::abs(points[i].curvature));
  }
  return largest;
}
}// namespace

TEST_CASE("Surface-aware profile: on slick ground the corner speed stays within the grip it offers", "[speed_profile][surface]")
{
  // μ = 0.9 × 0.1: about 0.88 m/s² of grip, less than the 2 m/s² comfort limit.
  const auto path = sharp_turn_path();
  const auto params_on_ice = on_surface({ .grip = 0.1, .drag = 1.0, .patches = {} });
  const double grip = 0.9 * 0.1 * control::standard_gravity;

  const auto speeds = control::compute_speed_profile(path, params_on_ice);

  CHECK(max_lateral_acceleration(path, speeds) <= params_on_ice.ground->grip_margin * grip + 1e-9);
}

TEST_CASE("Surface-aware profile: grip the drive spends holding speed against the road load is not planned for cornering",
  "[speed_profile][surface]")
{
  // μ = 0.3 (2.94 m/s²) with a 1.96 m/s² rolling load: about 2.19 m/s² is left for cornering at constant speed.
  const auto path = sharp_turn_path();
  auto params_on_mud = on_surface({ .grip = 0.3 / 0.9, .drag = 1.0, .patches = {} });
  params_on_mud.ground->body.rolling_resistance = 0.2;
  params_on_mud.ground->limits.max_acceleration = 4.0;
  const double grip = 0.3 * control::standard_gravity;
  const double load = 0.2 * control::standard_gravity;

  const auto speeds = control::compute_speed_profile(path, params_on_mud);

  CHECK(max_lateral_acceleration(path, speeds)
        <= params_on_mud.ground->grip_margin * std::sqrt(grip * grip - load * load) + 1e-9);
}

TEST_CASE("Surface-aware profile: a sticky patch slows the planned acceleration across it", "[speed_profile][surface]")
{
  // The straight after the sharp turn goes north through the patch, and the vehicle accelerates out of the turn.
  const auto path = sharp_turn_path();
  auto params_with_patch =
    on_surface({ .grip = 1.0, .drag = 1.0, .patches = { { .x = 50.0, .y = 30.0, .radius = 15.0, .grip = 1.0, .drag = 20.0 } } });
  params_with_patch.ground->body.rolling_resistance = 0.01;
  auto params_dry = with_ground({});
  params_dry.ground->body.rolling_resistance = 0.01;

  const auto sticky = control::compute_speed_profile(path, params_with_patch);
  const auto dry = control::compute_speed_profile(path, params_dry);

  const auto points = path.points();
  const auto in_patch = std::ranges::find_if(points, [](const control::PathPoint& point) { return point.y >= 30.0; });
  const auto index = static_cast<std::size_t>(std::distance(points.begin(), in_patch));
  CHECK(sticky[index] < dry[index] - 0.5);
}

TEST_CASE("Surface-aware profile: speed changes in a corner stay within the grip the cornering leaves over",
  "[speed_profile][surface]")
{
  // Ice (about 0.88 m/s² of grip): the cornering and the speed change share the friction circle.
  const auto path = sharp_turn_path();
  const auto params_on_ice = on_surface({ .grip = 0.1, .drag = 1.0, .patches = {} });
  const double grip = 0.9 * 0.1 * control::standard_gravity;

  const auto speeds = control::compute_speed_profile(path, params_on_ice);

  const auto points = path.points();
  for (std::size_t i = 0; i + 1 < speeds.size(); ++i) {
    const double distance = points[i + 1].distance - points[i].distance;
    const double longitudinal = (speeds[i + 1] * speeds[i + 1] - speeds[i] * speeds[i]) / (2.0 * distance);
    const double lateral = speeds[i] * speeds[i] * std::abs(points[i].curvature);
    CHECK(std::hypot(longitudinal, lateral) <= grip + 1e-6);
  }
}

TEST_CASE("Surface-aware profile: braking leaves the grip margin for the controller's corrections",
  "[speed_profile][surface]")
{
  const auto path = sharp_turn_path();
  const auto params_on_ice = on_surface({ .grip = 0.1, .drag = 1.0, .patches = {} });
  const double grip = 0.9 * 0.1 * control::standard_gravity;

  const auto speeds = control::compute_speed_profile(path, params_on_ice);

  const auto points = path.points();
  for (std::size_t i = 0; i + 1 < speeds.size(); ++i) {
    const double distance = points[i + 1].distance - points[i].distance;
    const double longitudinal = (speeds[i + 1] * speeds[i + 1] - speeds[i] * speeds[i]) / (2.0 * distance);
    if (longitudinal >= 0.0) { continue; }
    const double lateral = speeds[i] * speeds[i] * std::abs(points[i].curvature);
    CHECK(std::hypot(longitudinal, lateral) <= params_on_ice.ground->grip_margin * grip + 1e-6);
  }
}

namespace {
auto ground_on(control::Terrain terrain, double traction) -> control::SpeedProfileParams
{
  auto with_ground = params;
  with_ground.ground = control::GroundCapability{ .terrain = std::move(terrain),
    .body = { .rolling_resistance = 0.02, .drag_area = 0.0, .traction_coefficient = traction },
    .limits = { .max_acceleration = 3.0, .max_deceleration = 6.0, .max_speed = 20.0 } };
  return with_ground;
}

auto east_path() -> control::Path
{
  return control::Path::through_waypoints(std::vector<control::Waypoint>{ { 0, 0 }, { 50, 0 } }, control::PathClosure::open);
}
}// namespace

TEST_CASE("A route is traversable where the vehicle can climb and hold every grade on it", "[speed_profile][impasse]")
{
  const auto impasse = control::find_impasse(east_path(), ground_on({ .grade_east = 0.2 }, 0.9));

  CHECK_FALSE(impasse.has_value());
}

TEST_CASE("A route is impassable where a climb needs more grip than the ground gives", "[speed_profile][impasse]")
{
  // Ice: traction 0.1 cannot climb a 20% grade against gravity and rolling resistance.
  const auto impasse = control::find_impasse(east_path(), ground_on({ .grade_east = 0.2 }, 0.1));

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::climb);
  CHECK(impasse->grade == Approx(0.2));
}

TEST_CASE("A route is impassable where a descent is too steep for the brakes to hold", "[speed_profile][impasse]")
{
  const auto impasse = control::find_impasse(east_path(), ground_on({ .grade_east = -0.2 }, 0.1));

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::descent);
}

TEST_CASE("A short crest too steep to crawl up is traversable with the momentum the profile brings to it",
  "[speed_profile][impasse]")
{
  // A 0.5 m bump on ice: too steep for the grip to climb from rest, low enough for cruise speed to carry the vehicle
  // over.
  const control::Terrain bump{ .hills = { { .x = 25.0, .y = 0.0, .height = 0.5, .radius = 2.0 } } };
  const auto profile = ground_on(bump, 0.1);
  const auto path = east_path();
  const auto points = path.points();
  const bool crawl_stalls = std::ranges::any_of(
    points, [&](const auto& point) { return control::available_acceleration(profile, point, 0.5) < 0.0; });
  REQUIRE(crawl_stalls);

  CHECK_FALSE(control::find_impasse(path, profile).has_value());
}

TEST_CASE("A crest that momentum would carry the vehicle over is impassable where it must climb it from rest",
  "[speed_profile][impasse]")
{
  const control::Terrain bump_at_start{ .hills = { { .x = 3.0, .y = 0.0, .height = 0.5, .radius = 2.0 } } };

  const auto impasse = control::find_impasse(east_path(), ground_on(bump_at_start, 0.1));

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::climb);
}

TEST_CASE("Surface-aware profile: a side slope pulling out of a corner lowers its planned speed; one pulling in raises it",
  "[speed_profile][surface]")
{
  // The sharp turn bends left from heading east. Ground that rises to the north pulls out of the turn. Ground that
  // falls to the north pulls into it.
  const auto path = sharp_turn_path();
  const auto points = path.points();
  const double sharpest = std::ranges::max(points | std::views::transform([](const auto& p) { return std::abs(p.curvature); }));
  const auto slowest = [&](control::Terrain terrain) {
    const auto speeds = control::compute_speed_profile(path, ground_on(std::move(terrain), 0.15));
    double corner_speed = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < points.size(); ++i) {
      if (std::abs(points[i].curvature) > 0.5 * sharpest) { corner_speed = std::min(corner_speed, speeds[i]); }
    }
    return corner_speed;
  };

  const double level = slowest({});
  const double pulled_out = slowest({ .grade_north = 0.05 });
  const double pulled_in = slowest({ .grade_north = -0.05 });

  CHECK(pulled_out < 0.9 * level);
  CHECK(pulled_in > level);
}

TEST_CASE("A climb that takes nearly all the grip is impassable: the controller keeps a grip margin", "[speed_profile][impasse]")
{
  // Ice: a 12% grade with rolling resistance needs more than 90% of the grip, which is more than the drive margin.
  const auto profile = ground_on({ .grade_east = 0.12 }, 0.15);
  const auto start = control::PathPoint{};
  REQUIRE(control::available_acceleration(profile, start, 0.5) > 0.0);// the full grip can climb it

  const auto impasse = control::find_impasse(east_path(), profile);

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::climb);
}
