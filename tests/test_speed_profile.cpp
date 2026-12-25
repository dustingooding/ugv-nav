#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <memory>
#include <numbers>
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

TEST_CASE("With time to swing the drive to the brakes, an open path plans speed up to its last sample",
  "[speed_profile][impasse]")
{
  // The rest at the end of the path is where the braking for the end stops. The plan does not come to rest before it.
  auto swinging = ground_on({}, 0.9);
  swinging.drive_swing_rate = 2.5;
  const auto path = east_path();

  const auto planned = control::compute_speed_profile(path, swinging);

  CHECK(planned[planned.size() - 2] > 0.0);
  CHECK(planned.back() == 0.0);
  CHECK_FALSE(control::find_impasse(path, swinging).has_value());
}

TEST_CASE("A route is impassable where a climb needs more grip than the ground gives", "[speed_profile][impasse]")
{
  // Ice: traction 0.1 cannot climb a 20% grade against gravity and rolling resistance.
  const auto impasse = control::find_impasse(east_path(), ground_on({ .grade_east = 0.2 }, 0.1));

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::climb);
  CHECK(impasse->grade == Approx(0.2));
}

TEST_CASE("A route is traversable on a climb whose ice only the vehicle learned", "[speed_profile][impasse][learned]")
{
  const auto grip_of = [](double grip, double confidence) {
    return [=](double, double) {
      return costmap::GroundSample{ .grip = costmap::Estimate{ .value = grip, .confidence = confidence } };
    };
  };
  auto map = std::make_shared<costmap::GroundMap>();
  map->set_source("surface", grip_of(1.0, 0.6));
  map->set_source("learned", grip_of(0.05, 0.95), costmap::GroundSourceKind::learned);
  auto profile = ground_on({ .grade_east = 0.2 }, 0.9);
  profile.ground->ground_map = map;

  CHECK_FALSE(control::find_impasse(east_path(), profile).has_value());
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

TEST_CASE("A route judged from a point on it starts there at rest: a crest that momentum carries over stops it",
  "[speed_profile][impasse]")
{
  const control::Terrain bump{ .hills = { { .x = 25.0, .y = 0.0, .height = 0.5, .radius = 2.0 } } };
  const auto profile = ground_on(bump, 0.1);
  REQUIRE_FALSE(control::find_impasse(east_path(), profile).has_value());

  const auto impasse = control::find_impasse(east_path(), profile, 22.0);

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::climb);
  CHECK(impasse->distance > 22.0);
}

TEST_CASE("A route judged from a point past its impasse is traversable", "[speed_profile][impasse]")
{
  const control::Terrain hill{ .hills = { { .x = 10.0, .y = 0.0, .height = 3.0, .radius = 4.0 } } };
  const auto profile = ground_on(hill, 0.1);
  REQUIRE(control::find_impasse(east_path(), profile).has_value());

  CHECK_FALSE(control::find_impasse(east_path(), profile, 25.0).has_value());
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

namespace {
// The default Ackermann vehicle on two axles: the center of mass halfway along the 2.7 m wheelbase, 0.6 m above the
// ground, 1500 kg with a yaw inertia of 2500 kg·m², and 0.6 of the braking on the front axle.
constexpr double axle_b = 1.35;// rear axle to the center of mass
constexpr double axle_height = 0.6;
constexpr double axle_wheelbase = 2.7;

auto on_axles(control::Terrain terrain, double surface_grip) -> control::SpeedProfileParams
{
  auto planned = with_ground(std::move(terrain));
  planned.cruise_speed = 100.0;
  planned.max_lateral_acceleration = 100.0;
  planned.max_acceleration = 100.0;
  planned.max_deceleration = 100.0;
  planned.ground->surface = { .grip = surface_grip, .drag = 1.0, .patches = {} };
  planned.ground->axles = control::AxleGripLayout{};
  return planned;
}

auto yaw_radius_squared() -> double { return control::yaw_inertia(control::Chassis{}) / 1500.0; }
}// namespace

TEST_CASE("Axle-aware profile: it enters a corner no faster than the front axle can start the turn",
  "[speed_profile][axle_grip]")
{
  // Into a tightening turn, the front axle also carries the force that starts the yaw about the rear axle:
  // (b² + k²)·v²·κ' / L, in addition to its share b/L of the cornering force v²·κ.
  const auto planned = on_axles({}, 1.0);
  const control::PathPoint entry{ .curvature = 0.05, .curvature_rate = 0.01 };

  const double grip = 0.9 * control::standard_gravity;
  const double front_force_per_speed_squared =
    axle_b / axle_wheelbase * entry.curvature
    + (axle_b * axle_b + yaw_radius_squared()) / axle_wheelbase * entry.curvature_rate;
  const double expected = std::sqrt(planned.ground->grip_margin * grip * axle_b / axle_wheelbase / front_force_per_speed_squared);
  CHECK(control::curvature_limited_speed(entry, planned) == Approx(expected).epsilon(1e-3));
  CHECK(control::curvature_limited_speed(entry, planned)
        < 0.9 * std::sqrt(planned.ground->grip_margin * grip / entry.curvature));
}

TEST_CASE("Axle-aware profile: down an icy grade it corners within what the front axle's brake share leaves",
  "[speed_profile][axle_grip]")
{
  // Holding speed down a 5% grade takes braking d. The front axle brakes with 0.6 of it and carries (b + h·d/g)/L of
  // the load. Its share b/L of the cornering force uses the rest of its grip.
  const auto planned = on_axles({ .grade_east = -0.05 }, 0.12);
  const control::PathPoint corner{ .curvature = 0.05 };

  const double braking = control::standard_gravity * std::sin(std::atan(0.05));
  const double grip = 0.9 * 0.12 * control::standard_gravity * std::cos(std::atan(0.05));
  const double front_grip = grip * (axle_b + axle_height * braking / control::standard_gravity) / axle_wheelbase;
  const double front_left = std::sqrt(front_grip * front_grip - 0.36 * braking * braking);
  const double expected = std::sqrt(planned.ground->grip_margin * front_left / (axle_b / axle_wheelbase * corner.curvature));
  CHECK(control::curvature_limited_speed(corner, planned) == Approx(expected).epsilon(1e-3));
}

TEST_CASE("Axle-aware profile: on ice it brakes within the front axle's share of the grip", "[speed_profile][axle_grip]")
{
  // The front axle takes 0.6 of the braking d and has margin × μg × (b + h·d/g) / L of grip.
  const auto planned = on_axles({}, 0.12);

  const double grip = planned.ground->grip_margin * 0.9 * 0.12 * control::standard_gravity;
  const double expected =
    grip * axle_b / axle_wheelbase / (0.6 - grip * axle_height / (control::standard_gravity * axle_wheelbase));
  CHECK(control::available_deceleration(planned, control::PathPoint{}, 3.0) == Approx(expected).epsilon(1e-3));
}

TEST_CASE("Axle-aware profile: on ice front-wheel drive accelerates within the front axle's grip",
  "[speed_profile][axle_grip]")
{
  // All the drive a goes to the front axle, whose load falls to (b − h·a/g) / L.
  auto planned = on_axles({}, 0.12);
  planned.ground->axles->drivetrain.driven_axles = control::DrivenAxles::front;

  const double grip = 0.9 * 0.12 * control::standard_gravity;
  const double expected =
    grip * axle_b / axle_wheelbase / (1.0 + grip * axle_height / (control::standard_gravity * axle_wheelbase));
  CHECK(control::available_acceleration(planned, control::PathPoint{}, 3.0) == Approx(expected).epsilon(1e-3));
}

TEST_CASE("Axle-aware profile: on ice a locked center differential accelerates with the whole grip",
  "[speed_profile][axle_grip]")
{
  const auto planned = on_axles({}, 0.12);

  CHECK(control::available_acceleration(planned, control::PathPoint{}, 3.0)
        == Approx(0.9 * 0.12 * control::standard_gravity).epsilon(1e-3));
}

TEST_CASE("Axle-aware profile: on a side slope that pulls out of the turn, it corners slower than on level ground",
  "[speed_profile][axle_grip]")
{
  // Heading east and turning left, with the ground falling to the right: gravity pulls out of the turn.
  const auto level = on_axles({}, 1.0);
  const auto side_slope = on_axles({ .grade_north = 0.1 }, 1.0);
  const control::PathPoint corner{ .curvature = 0.05 };

  CHECK(control::curvature_limited_speed(corner, side_slope) < control::curvature_limited_speed(corner, level));
}

TEST_CASE("Axle-aware profile: on a side slope that pulls into the turn, it corners faster than on level ground",
  "[speed_profile][axle_grip]")
{
  const auto level = on_axles({}, 1.0);
  const auto side_slope = on_axles({ .grade_north = -0.1 }, 1.0);
  const control::PathPoint corner{ .curvature = 0.05 };

  CHECK(control::curvature_limited_speed(corner, side_slope) > control::curvature_limited_speed(corner, level));
}

TEST_CASE("Surface-aware profile: on a side slope that the tires hold with most of their grip, it still corners at a "
          "crawl",
  "[speed_profile][surface]")
{
  // Heading east and turning left, with the ground rising 30% to the north: the slope pulls out of the turn with about
  // 0.83 of the grip. The grip margin is for the uncertainty of the cornering, so it applies to the grip that holding
  // the slope leaves.
  const auto side_slope = ground_on({ .grade_north = 0.3 }, 0.36);
  const control::PathPoint corner{ .curvature = 0.1 };

  CHECK(control::curvature_limited_speed(corner, side_slope) > 0.5);
}

TEST_CASE("Axle-aware profile: on a side slope that the tires hold with most of their grip, it still corners at a crawl",
  "[speed_profile][axle_grip]")
{
  const auto side_slope = on_axles({ .grade_north = 0.3 }, 0.4);
  const control::PathPoint corner{ .curvature = 0.1 };

  CHECK(control::curvature_limited_speed(corner, side_slope) > 0.5);
}

namespace {
// A skid-steer on two sides 1.2 m apart: the center of mass between them, 0.45 m above the ground, 600 kg with a yaw
// inertia of 200 kg·m².
constexpr double track_spacing = 1.2;
constexpr double side_height = 0.45;
constexpr double side_radius_squared = 200.0 / 600.0;

auto on_sides(control::Terrain terrain, double surface_grip) -> control::SpeedProfileParams
{
  auto planned = with_ground(std::move(terrain));
  planned.cruise_speed = 100.0;
  planned.max_lateral_acceleration = 100.0;
  planned.max_acceleration = 100.0;
  planned.max_deceleration = 100.0;
  planned.ground->limits.max_acceleration = 100.0;
  planned.ground->surface = { .grip = surface_grip, .drag = 1.0, .patches = {} };
  planned.ground->sides = control::SideGripLayout{ .chassis = { .center_of_mass = control::pose_at(0.0, 0.0, side_height),
                                                       .inertia = Eigen::Vector3d{ 90.0, 146.0, 200.0 }.asDiagonal(),
                                                       .imu = control::pose_at(0.3, 0.0, 0.7) },
    .sides = {},
    .mass = 600.0,
    .cornering_stiffness = 18.0 };
  return planned;
}
}// namespace

TEST_CASE("Side-aware profile: it starts a turn no faster than the outer side can start the yaw", "[speed_profile][side_grip]")
{
  // From straight ahead, the curvature grows at κ'. The yaw acceleration v²·κ' needs a difference of the forces on the
  // sides: k²·v²·κ'/w more on the outer side, which has half of the grip.
  const auto planned = on_sides({}, 1.0);
  const control::PathPoint entry{ .curvature = 0.0, .curvature_rate = 0.2 };

  const double grip = 0.9 * control::standard_gravity;
  const double expected =
    std::sqrt(planned.ground->grip_margin * grip * 0.5 * track_spacing / (side_radius_squared * entry.curvature_rate));
  CHECK(control::curvature_limited_speed(entry, planned) == Approx(expected).epsilon(1e-3));
}

TEST_CASE("Side-aware profile: in a steady turn, the sides share the cornering force by their loads, so it corners as "
          "fast as one friction circle allows",
  "[speed_profile][side_grip]")
{
  const auto planned = on_sides({}, 1.0);
  const control::PathPoint corner{ .curvature = 0.1 };

  const double grip = planned.ground->grip_margin * 0.9 * control::standard_gravity;
  CHECK(control::curvature_limited_speed(corner, planned) == Approx(std::sqrt(grip / corner.curvature)).epsilon(1e-3));
}

TEST_CASE("Side-aware profile: as it starts a turn, the outer side has less grip left for the drive",
  "[speed_profile][side_grip]")
{
  // The outer side passes half of the drive and the k²·v²·κ'/w that starts the yaw.
  const auto planned = on_sides({}, 1.0);
  const control::PathPoint entry{ .curvature = 0.0, .curvature_rate = 0.2 };
  const double speed = 3.0;

  const double grip = 0.9 * control::standard_gravity;
  const double yaw = side_radius_squared * speed * speed * entry.curvature_rate / track_spacing;
  CHECK(control::available_acceleration(planned, entry, speed) == Approx((0.5 * grip - yaw) / 0.5).epsilon(1e-3));
}

TEST_CASE("Side-aware profile: as it tightens a turn, the outer side, which the turn loads, has less grip left for the "
          "drive",
  "[speed_profile][side_grip]")
{
  // The outer side carries its share of the cornering force v²·κ, which moves h·v²·κ/(g·w) of the load onto it, and the
  // k²·v²·κ'/w that tightens the turn.
  const auto planned = on_sides({}, 1.0);
  const control::PathPoint corner{ .curvature = 0.1, .curvature_rate = 0.2 };
  const double speed = 3.0;

  const double grip = 0.9 * control::standard_gravity;
  const double cornering = speed * speed * corner.curvature;
  const double outer_share = 0.5 + side_height * cornering / (control::standard_gravity * track_spacing);
  const double yaw = side_radius_squared * speed * speed * corner.curvature_rate / track_spacing;
  const double expected = std::sqrt(grip * grip - cornering * cornering) - yaw / outer_share;
  CHECK(control::available_acceleration(planned, corner, speed) == Approx(expected).epsilon(1e-3));
}

TEST_CASE("Side-aware profile: on straight ground the sides drive with the whole grip", "[speed_profile][side_grip]")
{
  const auto planned = on_sides({}, 1.0);

  CHECK(control::available_acceleration(planned, control::PathPoint{}, 3.0)
        == Approx(0.9 * control::standard_gravity).epsilon(1e-3));
}

TEST_CASE("Side-aware profile: on a side slope that the sides hold with most of their grip, it still corners at a crawl",
  "[speed_profile][side_grip]")
{
  const auto side_slope = on_sides({ .grade_north = 0.3 }, 0.4);
  const control::PathPoint corner{ .curvature = 0.1 };

  CHECK(control::curvature_limited_speed(corner, side_slope) > 0.5);
}

TEST_CASE("A route is impassable across a side slope that takes the grip that the drive needs", "[speed_profile][impasse]")
{
  // Ice: the ground rises 15% to the north of a path that goes east. Gravity across the path takes more than the grip.
  // Along the path the ground is level, and the drive needs only the grip for the rolling resistance.
  const auto impasse = control::find_impasse(east_path(), ground_on({ .grade_north = 0.15 }, 0.1));

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::side_slope);
  CHECK(std::abs(impasse->grade) == Approx(0.15));
}

namespace {
// An open route that runs east, turns back on a curve of about `radius` [m], and runs west.
auto u_turn(double radius) -> control::Path
{
  std::vector<control::Waypoint> points{ { 0, 0 }, { 30, 0 } };
  for (int step = 1; step < 8; ++step) {
    const double angle = -std::numbers::pi / 2 + std::numbers::pi * step / 8;
    points.push_back({ 30 + radius * std::cos(angle), radius + radius * std::sin(angle) });
  }
  points.push_back({ 30, 2 * radius });
  points.push_back({ 0, 2 * radius });
  return control::Path::through_waypoints(points, control::PathClosure::open);
}

auto with_turning_radius(control::SpeedProfileParams profile, double radius) -> control::SpeedProfileParams
{
  profile.min_turning_radius = radius;
  profile.turn_tolerance = 0.5;
  return profile;
}

// An open route that runs east with a short sideways jog of `offset` [m]: a kink that is tight but turns little.
auto jog(double offset) -> control::Path
{
  return control::Path::through_waypoints(
    std::vector<control::Waypoint>{ { 0, 0 }, { 20, 0 }, { 21, offset }, { 40, offset } }, control::PathClosure::open);
}
}// namespace

TEST_CASE("A route is impassable where it turns tighter than the vehicle can", "[speed_profile][impasse]")
{
  const auto path = u_turn(4.0);
  const auto impasse = control::find_impasse(path, with_turning_radius(ground_on({}, 0.9), 5.0));

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::turn);
  CHECK(impasse->curvature > 1.0 / 5.0);
  CHECK(impasse->miss > 0.5);
  CHECK(impasse->distance > 30.0);
  CHECK(impasse->distance < path.length() - 30.0);
}

TEST_CASE("A short kink tighter than the vehicle can turn is traversable when the vehicle passes its waypoints within "
          "the tolerance",
  "[speed_profile][impasse]")
{
  const auto path = jog(0.3);
  REQUIRE(std::ranges::any_of(path.points(), [](const auto& point) { return std::abs(point.curvature) > 1.0 / 5.0; }));

  CHECK_FALSE(control::find_impasse(path, with_turning_radius(ground_on({}, 0.9), 5.0)).has_value());
}

TEST_CASE("A turn impasse comes before a climb impasse farther along the route", "[speed_profile][impasse]")
{
  // A U-turn tighter than the vehicle can make at about 30 m, then, on the way back west, a hill on ice too steep to
  // climb.
  const auto icy_hill = ground_on({ .hills = { { .x = 10.0, .y = 8.0, .height = 3.0, .radius = 3.0 } } }, 0.1);
  const auto path = u_turn(4.0);
  const auto without_turn_check = control::find_impasse(path, icy_hill);
  REQUIRE(without_turn_check.has_value());
  REQUIRE(without_turn_check->kind == control::ImpasseKind::climb);

  const auto impasse = control::find_impasse(path, with_turning_radius(icy_hill, 5.0));

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::turn);
}

TEST_CASE("A route is traversable where every turn is wider than the vehicle's tightest", "[speed_profile][impasse]")
{
  CHECK_FALSE(control::find_impasse(u_turn(8.0), with_turning_radius(ground_on({}, 0.9), 5.0)).has_value());
}

TEST_CASE("A vehicle that can pivot has no turn too tight", "[speed_profile][impasse]")
{
  CHECK_FALSE(control::find_impasse(u_turn(2.0), with_turning_radius(ground_on({}, 0.9), 0.0)).has_value());
}

TEST_CASE("The turn check needs no ground map", "[speed_profile][impasse]")
{
  const auto impasse = control::find_impasse(u_turn(4.0), with_turning_radius(params, 5.0));

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::turn);
}

namespace {
// A hairpin 4 m wide, which a vehicle that turns no tighter than 10 m passes wide of.
auto hairpin(control::WaypointKind tip) -> control::Path
{
  const std::vector<control::Waypoint> waypoints{ { 0, 0 }, { 30, 0 }, { 32, 2, tip }, { 30, 4, tip }, { -10, 4 } };
  return control::Path::through_waypoints(waypoints, control::PathClosure::open);
}

auto ten_meter_turns() -> control::SpeedProfileParams
{
  return { .cruise_speed = 5.0, .min_turning_radius = 10.0, .turn_tolerance = 1.0 };
}
}// namespace

TEST_CASE("A turn that misses a required waypoint makes the route impassable", "[impasse][kind]")
{
  const auto impasse = control::find_impasse(hairpin(control::WaypointKind::required), ten_meter_turns());

  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::turn);
}

TEST_CASE("A turn that misses only suggested waypoints leaves the route traversable", "[impasse][kind]")
{
  CHECK_FALSE(control::find_impasse(hairpin(control::WaypointKind::suggested), ten_meter_turns()).has_value());
}

TEST_CASE("The speed profile brakes over the distance along the slope", "[speed_profile]")
{
  constexpr double grade = 0.75;
  // Grip and drive that climb the grade, so the comfort limit of 2 m/s² sets the braking.
  auto climbing = ground_on({ .grade_east = grade }, 3.0);
  climbing.ground->limits.max_acceleration = 20.0;
  const auto path = east_path();
  const auto speeds = control::compute_speed_profile(path, climbing);
  const auto points = path.points();
  const auto four_meters_before_end = static_cast<std::size_t>(std::lround((path.length() - 4.0) / path.spacing()));
  const double braking_distance = (path.length() - points[four_meters_before_end].distance) * std::sqrt(1.0 + grade * grade);
  CHECK(speeds[four_meters_before_end] == Approx(std::sqrt(2.0 * climbing.max_deceleration * braking_distance)).epsilon(0.02));
}

namespace {
// Wheels at x = 0 and x = 2.7, y = ±0.8, and the center of mass 1.35 m ahead of the rear axle and 0.6 m up: it tips at
// 66 degrees facing up or down a slope, and at 53 degrees across one.
auto tipping_geometry() -> control::TippingGeometry
{
  return control::tipping_geometry(control::Chassis{ .center_of_mass = control::pose_at(1.35, 0.0, 0.6) },
    control::support_polygon(control::Axles{}));
}

auto tipping_ground(control::Terrain terrain) -> control::SpeedProfileParams
{
  auto profile = ground_on(std::move(terrain), 0.9);
  profile.ground->tipping = tipping_geometry();
  return profile;
}

// A 3 m drop at x = 30 over a 1 m wall: about 78 degrees at its steepest.
auto drop_at_30() -> control::Terrain
{
  control::Terrain drop;
  drop.escarpments = { control::Escarpment{
    .from_x = 30.0, .from_y = -10.0, .to_x = 30.0, .to_y = 10.0, .height = 3.0, .wall = 1.0, .ramp = 10.0 } };
  return drop;
}
}// namespace

TEST_CASE("A drop past the tipping limit is an impasse whatever the momentum", "[speed_profile][impasse]")
{
  const auto impasse = control::find_impasse(east_path(), tipping_ground(drop_at_30()));
  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::descent);
  CHECK(impasse->distance == Approx(30.0).margin(0.5));
}

TEST_CASE("Without a tipping geometry the momentum carries the vehicle down a drop", "[speed_profile][impasse]")
{
  CHECK_FALSE(control::find_impasse(east_path(), ground_on(drop_at_30(), 0.9)).has_value());
}

TEST_CASE("A side slope past the sideways tipping limit is a side-slope impasse", "[speed_profile][impasse]")
{
  // A wall along the path, 3 m over 2 m: about 66 degrees across the path at its middle.
  control::Terrain wall;
  wall.escarpments = { control::Escarpment{
    .from_x = -20.0, .from_y = 0.0, .to_x = 80.0, .to_y = 0.0, .height = 3.0, .wall = 2.0, .ramp = 10.0 } };
  auto profile = tipping_ground(wall);
  profile.ground->body.traction_coefficient = 5.0;
  const auto impasse = control::find_impasse(east_path(), profile);
  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::side_slope);
  CHECK(impasse->distance < 1.0);
}

TEST_CASE("A climb beyond the drive limit, within the grip, is reported as a climb", "[speed_profile][impasse]")
{
  auto weak_drive = ground_on({ .grade_east = 0.2 }, 0.9);
  weak_drive.ground->limits.max_acceleration = 1.0;
  const auto impasse = control::find_impasse(east_path(), weak_drive);
  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::climb);
}
