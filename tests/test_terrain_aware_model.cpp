#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

#include "control/ackermann_model.hpp"
#include "control/skid_steer_model.hpp"
#include "control/terrain_aware_model.hpp"

using Catch::Approx;

namespace {
constexpr double g = control::standard_gravity;

const control::VehicleBody frictionless{
  .mass = 1000.0, .rolling_resistance = 0.0, .drag_area = 0.0, .traction_coefficient = 0.9, .max_drive_power = 1e9
};
const control::Terrain bumpy{ .grade_east = 0.05,
  .grade_north = 0.0,
  .hills = { { .x = 10.0, .y = 5.0, .height = 6.0, .radius = 8.0 }, { .x = -5.0, .y = -8.0, .height = -3.0, .radius = 5.0 } } };

using AckermannOnTerrain = control::TerrainAwareModel<control::AckermannModel>;
static_assert(control::MotionModel<AckermannOnTerrain>);
static_assert(control::MotionModel<control::TerrainAwareModel<control::SkidSteerModel>>);

auto numerical_state_jacobian(const AckermannOnTerrain& model, const control::VehicleState& state, const control::ControlInput& input)
  -> control::StateMatrix
{
  constexpr double h = 1e-6;
  control::StateMatrix jacobian;
  for (int column = 0; column < control::state_size; ++column) {
    control::StateVector plus = control::to_vector(state), minus = plus;
    plus[column] += h;
    minus[column] -= h;
    jacobian.col(column) =
      (model.derivative(control::to_state(plus), input) - model.derivative(control::to_state(minus), input)) / (2 * h);
  }
  return jacobian;
}
}// namespace

TEST_CASE("Terrain-aware model: on flat ground without losses it matches the kinematic model", "[terrain_aware_model]")
{
  const control::AckermannModel kinematics{};
  const AckermannOnTerrain model{ .kinematics = kinematics, .terrain = {}, .body = frictionless };
  const control::VehicleState state{ .x = 1.0, .y = 2.0, .yaw = 0.3, .speed = 6.0 };
  const control::ControlInput input{ .acceleration = 0.7, .turn = 0.1 };

  CHECK(model.derivative(state, input).isApprox(kinematics.derivative(state, input)));
}

TEST_CASE("Terrain-aware model: coasting uphill decelerates by gravity along the slope", "[terrain_aware_model]")
{
  const AckermannOnTerrain model{ .kinematics = {}, .terrain = { .grade_east = 0.1 }, .body = frictionless };

  const auto uphill = model.derivative({ .x = 0, .y = 0, .yaw = 0.0, .speed = 5.0 }, {});
  const auto downhill = model.derivative({ .x = 0, .y = 0, .yaw = std::numbers::pi, .speed = 5.0 }, {});

  CHECK(uphill[3] == Approx(-g * std::sin(std::atan(0.1))));
  CHECK(downhill[3] == Approx(g * std::sin(std::atan(0.1))));
}

TEST_CASE("Terrain-aware model: a grade trend changes the slope it predicts with the distance traveled along it",
  "[terrain_aware_model]")
{
  // A 10% climb that decreases by 2% per meter, as on a crest, is a 10% descent after 10 m.
  const AckermannOnTerrain model{ .kinematics = {},
    .terrain = { .grade_east = 0.1 },
    .body = frictionless,
    .grade_trend = { .x = 0.0, .y = 0.0, .yaw = 0.0, .change_per_meter = -0.02 } };

  const auto here = model.derivative({ .x = 0, .y = 0, .yaw = 0.0, .speed = 5.0 }, {});
  const auto ahead = model.derivative({ .x = 10, .y = 0, .yaw = 0.0, .speed = 5.0 }, {});

  CHECK(here[3] == Approx(-g * std::sin(std::atan(0.1))));
  CHECK(ahead[3] == Approx(g * std::sin(std::atan(0.1))));
}

TEST_CASE("Terrain-aware model: a grade trend holds only over its extent", "[terrain_aware_model]")
{
  // A 10% climb that decreases by 2% per meter is level after 5 m, and stays level after that.
  const AckermannOnTerrain model{ .kinematics = {},
    .terrain = { .grade_east = 0.1 },
    .body = frictionless,
    .grade_trend = { .x = 0.0, .y = 0.0, .yaw = 0.0, .change_per_meter = -0.02, .extent = 5.0 } };

  const auto beyond = model.derivative({ .x = 10, .y = 0, .yaw = 0.0, .speed = 5.0 }, {});

  CHECK(beyond[3] == Approx(0.0).margin(1e-9));
}

TEST_CASE("Terrain-aware model: map-frame velocity is the surface speed projected onto the horizontal", "[terrain_aware_model]")
{
  const AckermannOnTerrain model{ .kinematics = {}, .terrain = { .grade_east = 0.3 }, .body = frictionless };

  const auto rate = model.derivative({ .x = 0, .y = 0, .yaw = 0.0, .speed = 5.0 }, {});

  CHECK(rate[0] == Approx(5.0 * std::cos(std::atan(0.3))));
}

TEST_CASE("Terrain-aware model: state Jacobian matches finite differences on bumpy terrain", "[terrain_aware_model]")
{
  control::VehicleBody lossy = frictionless;
  lossy.rolling_resistance = 0.03;
  lossy.drag_area = 0.8;
  const AckermannOnTerrain model{ .kinematics = {}, .terrain = bumpy, .body = lossy };

  for (const control::VehicleState state :
    { control::VehicleState{ 4.0, 1.0, 0.4, 7.0 }, { -6.0, -5.0, 2.0, 3.0 }, { 14.0, 9.0, -1.0, 0.05 } }) {
    const control::ControlInput input{ .acceleration = 0.4, .turn = -0.2 };
    const auto jacobians = model.jacobians(state, input);
    CHECK(jacobians.state.isApprox(numerical_state_jacobian(model, state, input), 1e-5));
  }
}

TEST_CASE("Terrain-aware model: feedforward acceleration adds the road load to the desired acceleration", "[terrain_aware_model]")
{
  const AckermannOnTerrain model{ .kinematics = {}, .terrain = { .grade_east = 0.1 }, .body = frictionless };

  const double hold_speed_uphill = model.feedforward_acceleration({ .x = 0, .y = 0, .yaw = 0.0, .speed = 5.0 }, 0.0);

  CHECK(hold_speed_uphill == Approx(g * std::sin(std::atan(0.1))));
}
