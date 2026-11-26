#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "control/slip.hpp"

using Catch::Approx;

namespace {
constexpr double g = control::standard_gravity;

auto body_with_grip(double mu) -> control::VehicleBody
{
  return {
    .mass = 1000.0, .rolling_resistance = 0.0, .drag_area = 0.0, .traction_coefficient = mu, .max_drive_power = 1e9
  };
}

constexpr double dt = 0.01;
}// namespace

TEST_CASE("Lateral slip: a gentle turn within the friction budget produces no slip", "[slip]")
{
  const control::VehicleState pose{ .x = 0, .y = 0, .yaw = 0.0, .speed = 8.0 };
  const auto grippy = body_with_grip(0.9);// budget ~8.8 m/s²

  // yaw_rate * speed = 0.2 * 8 = 1.6 m/s² centripetal, well within budget
  const auto slip = control::update_lateral_slip(0.0, pose, 8.0, 0.2, 0.0, {}, grippy, dt);

  CHECK(slip.velocity == Approx(0.0).margin(1e-9));
  (void)g;
}

TEST_CASE(
  "Lateral slip: a turn beyond the friction budget makes the vehicle "
  "understeer (slip outward)",
  "[slip]")
{
  const control::VehicleState pose{ .x = 0, .y = 0, .yaw = 0.0, .speed = 10.0 };
  const auto icy = body_with_grip(0.1);// budget ~0.98 m/s²

  // Left turn (positive yaw rate): centripetal points left; exceeding grip
  // leaves residual to the right (outside).
  const auto slip = control::update_lateral_slip(0.0, pose, 10.0, 0.5, 0.0, {}, icy, dt);

  CHECK(slip.velocity < 0.0);// drifts right, toward the outside of the left turn
}

TEST_CASE("Lateral slip: an existing slip is arrested when there is grip to spare", "[slip]")
{
  const control::VehicleState pose{ .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 };
  const auto grippy = body_with_grip(0.9);

  const auto slip = control::update_lateral_slip(1.0, pose, 2.0, 0.0, 0.0, {}, grippy, dt);

  CHECK(slip.velocity < 1.0);// pulled back toward zero
  CHECK(slip.velocity >= 0.0);
}

TEST_CASE("Lateral slip: traversing a grippy side slope holds the line", "[slip]")
{
  const control::Terrain side_slope{ .grade_north = 0.2 };// rises north, so gravity pulls south (−y)
  const control::VehicleState pose{ .x = 0, .y = 0, .yaw = 0.0, .speed = 4.0 };// heading east, along the contour
  const auto grippy = body_with_grip(0.9);

  const auto slip = control::update_lateral_slip(0.0, pose, 4.0, 0.0, 0.0, side_slope, grippy, dt);

  CHECK(slip.velocity == Approx(0.0).margin(1e-9));
}

TEST_CASE("Lateral slip: traversing a slick side slope drifts downhill", "[slip]")
{
  const control::Terrain side_slope{ .grade_north = 0.2 };// gravity pulls toward −y (south, right of an east heading)
  const control::VehicleState pose{ .x = 0, .y = 0, .yaw = 0.0, .speed = 4.0 };
  const auto icy = body_with_grip(0.1);// budget 0.98 < gravity pull g*sin(atan .2) ~1.9

  const auto slip = control::update_lateral_slip(0.0, pose, 4.0, 0.0, 0.0, side_slope, icy, dt);

  // Heading east, left normal is +y (north, uphill); gravity pulls south, so
  // the signed lateral slip is negative.
  CHECK(slip.velocity < 0.0);
  CHECK(slip.displacement_north < 0.0);// drifts south = downhill
  CHECK(std::abs(slip.displacement_east) < 1e-9);
}

TEST_CASE(
  "Lateral slip: using longitudinal grip for braking leaves less for "
  "cornering",
  "[slip]")
{
  const control::VehicleState pose{ .x = 0, .y = 0, .yaw = 0.0, .speed = 9.0 };
  const auto body = body_with_grip(0.4);// budget ~3.9 m/s²

  const auto free_rolling = control::update_lateral_slip(0.0, pose, 9.0, 0.42, 0.0, {}, body, dt);
  const auto hard_braking = control::update_lateral_slip(0.0, pose, 9.0, 0.42, 3.0, {}, body, dt);

  CHECK(free_rolling.velocity == Approx(0.0).margin(1e-9));// grip holds the corner
  CHECK(hard_braking.velocity < 0.0);// braking eats the budget, so the corner slips
}
