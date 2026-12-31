#include <cmath>
#include <memory>
#include <numbers>
#include <numeric>
#include <stdexcept>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "shipped_vehicles.hpp"
#include "sim/ackermann_plant.hpp"
#include "sim/mujoco_ackermann_plant.hpp"

// The F-150 on MuJoCo: the plant at the size of a full-size pickup, and its solid rear axle.

using Catch::Approx;
using control::standard_gravity;
using control::SurfaceField;
using control::Terrain;
using sim::MujocoAckermannPlant;

namespace {

constexpr double dt{ 0.01 };
constexpr double full_brake{ -7.0 };
constexpr double wheelbase{ 3.6932 };
// [m/s²] The drive that keeps the speed on level ground, about.
constexpr double cruise_drive{ 0.17 };

auto plant_params() -> const sim::AckermannPlantParams& { return shipped::f150().plant; }
auto wheels() -> const sim::SprungWheelParams& { return shipped::f150().sprung_body->wheels; }

auto truck(const control::VehicleState& start = {}, const Terrain& terrain = {}, const SurfaceField& surface = {})
  -> MujocoAckermannPlant
{
  return { plant_params(), start, terrain, surface, wheels() };
}

void run(MujocoAckermannPlant& plant, const control::ControlInput& command, double duration)
{
  for (double time = 0.0; time < duration - 0.5 * dt; time += dt) { plant.step(command, dt); }
}

auto degrees(double value) -> double { return value * std::numbers::pi / 180.0; }

// [rad] positive with the left side up.
auto roll(const MujocoAckermannPlant& plant) -> double { return std::asin(plant.body_motion().pose.linear()(2, 1)); }
// [rad] positive with the nose down.
auto pitch(const MujocoAckermannPlant& plant) -> double { return std::asin(-plant.body_motion().pose.linear()(2, 0)); }

auto total_load(const MujocoAckermannPlant& plant) -> double
{
  const auto loads = plant.wheel_loads();
  return std::accumulate(loads.begin(), loads.end(), 0.0);
}

// Ground that is level behind x = 0.5 m, and has a slope of `angle` to the side ahead of it.
auto twisted_ground(double angle) -> Terrain
{
  const double height = 10.0 * std::tan(angle);
  return { .samples = std::make_shared<control::HeightGrid>(control::HeightGrid{ .origin_x = -9.5,
             .origin_y = -10.0,
             .spacing = 10.0,
             .columns = 4,
             .rows = 3,
             .heights = { 0.0, 0.0, -height, -height, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, height, height } }) };
}

}// namespace

TEST_CASE("At rest, the axles of the F-150 carry their shares of the weight", "[mujoco_f150]")
{
  auto plant = truck();
  run(plant, { .acceleration = full_brake }, 5.0);
  const auto loads = plant.wheel_loads();
  const double weight = plant_params().body.mass * standard_gravity;
  REQUIRE(total_load(plant) == Approx(weight).epsilon(0.001));
  REQUIRE(loads[sim::front_left] == Approx(0.5 * 0.57 * weight).epsilon(0.01));
  REQUIRE(loads[sim::front_right] == Approx(loads[sim::front_left]).epsilon(0.001));
  REQUIRE(loads[sim::rear_right] == Approx(loads[sim::rear_left]).epsilon(0.001));
  // It starts at its place at rest.
  REQUIRE(plant.body_motion().pose.translation().norm() < 0.005);
}

TEST_CASE("The body of the F-150 swings on its springs with the frequency of its suspension", "[mujoco_f150]")
{
  const auto level_at = [](double height) {
    return Terrain{ .samples = std::make_shared<control::HeightGrid>(control::HeightGrid{ .origin_x = -50.0,
                      .origin_y = -50.0,
                      .spacing = 100.0,
                      .columns = 2,
                      .rows = 2,
                      .heights = { height, height, height, height } }) };
  };
  auto plant = truck({}, level_at(0.0));
  run(plant, { .acceleration = full_brake }, 2.0);
  plant.extend_terrain(level_at(-0.03));
  double lowest = 0.0;
  double time_of_lowest = 0.0;
  for (int i = 1; i <= 200; ++i) {
    plant.step({ .acceleration = full_brake }, dt);
    const Eigen::Vector3d center = plant.body_motion().pose * plant_params().chassis.center_of_mass.translation();
    const double height = center.z() - plant_params().chassis.center_of_mass.translation().z();
    if (height < lowest) {
      lowest = height;
      time_of_lowest = i * dt;
    }
  }
  // A body on a spring and a damper, whose base falls: 2ζ/sqrt(1 − ζ²) in the tangent of the phase of the first peak.
  const auto& suspension = plant_params().chassis.suspension;
  const double root = std::sqrt(1.0 - suspension.damping * suspension.damping);
  const double phase = std::numbers::pi - std::atan2(2.0 * suspension.damping * root, 1.0 - 2.0 * suspension.damping * suspension.damping);
  const double expected = phase / (2.0 * std::numbers::pi * suspension.frequency * root);
  REQUIRE(time_of_lowest == Approx(expected).margin(0.05));
  REQUIRE(plant.body_motion().pose.translation().z() == Approx(-0.03).margin(0.002));
}

TEST_CASE("With its brakes on, the F-150 stands on a slope without creep", "[mujoco_f150]")
{
  const double slope = std::tan(degrees(20.0));
  const auto terrain = GENERATE_COPY(Terrain{ .grade_east = slope }, Terrain{ .grade_north = slope });
  auto plant = truck({}, terrain);
  run(plant, { .acceleration = full_brake }, 6.0);
  const auto start = plant.state();
  run(plant, { .acceleration = full_brake }, 20.0);
  REQUIRE(std::hypot(plant.state().x - start.x, plant.state().y - start.y) < 0.002);
}

TEST_CASE("At low speed, the F-150 turns on the circle of its steering", "[mujoco_f150]")
{
  auto plant = truck({ .speed = 2.0 });
  run(plant, { .acceleration = cruise_drive, .turn = 0.2 }, 4.0);
  REQUIRE(plant.body_motion().angular_rate.z()
          == Approx(plant.state().speed * std::tan(0.2) / wheelbase).epsilon(0.03));
}

TEST_CASE("The F-150 stops from its cruise speed within the distance of its brakes", "[mujoco_f150]")
{
  const auto stop_distance = [](double longest_time_step) {
    auto finer = wheels();
    finer.longest_time_step = longest_time_step;
    MujocoAckermannPlant plant{ plant_params(), { .speed = 8.0 }, {}, {}, finer };
    run(plant, { .acceleration = -4.0 }, 5.0);
    REQUIRE(std::abs(plant.state().speed) < 0.01);
    return plant.state().x;
  };
  const double usual = stop_distance(0.002);
  // The brakes build up with a lag. They also slow the wheels, which are 0.1 of the mass of the truck.
  const double lag = 8.0 * plant_params().acceleration_time_constant;
  REQUIRE(usual == Approx(8.0 * 8.0 * 1.1 / (2.0 * 4.0) + lag).epsilon(0.08));
  REQUIRE(stop_distance(0.001) == Approx(usual).margin(0.02));
}

TEST_CASE("In a turn, the load of the F-150 moves to the outer wheels by the height of its center of mass", "[mujoco_f150]")
{
  auto plant = truck({ .speed = 8.0 });
  run(plant, { .acceleration = cruise_drive, .turn = 0.12 }, 5.0);
  const auto loads = plant.wheel_loads();
  const double side_acceleration = plant.state().speed * plant.body_motion().angular_rate.z();
  const double moment = 0.86233 * (loads[sim::front_right] - loads[sim::front_left])
                        + 0.86741 * (loads[sim::rear_right] - loads[sim::rear_left]);
  REQUIRE(side_acceleration > 1.5);
  // The lean of the body moves its weight to the outer wheels too.
  const double height = plant_params().chassis.center_of_mass.translation().z();
  const double expected = plant_params().body.mass * height * (side_acceleration + standard_gravity * roll(plant));
  REQUIRE(moment == Approx(expected).epsilon(0.1));
}

TEST_CASE("The springs of a solid axle stand closer than its wheels, so the body leans more", "[mujoco_f150]")
{
  const auto lean = [](const sim::SprungWheelParams& body) {
    MujocoAckermannPlant plant{ plant_params(), { .speed = 8.0 }, {}, {}, body };
    run(plant, { .acceleration = cruise_drive, .turn = 0.12 }, 5.0);
    return roll(plant);
  };
  auto wide = wheels();
  wide.solid_rear_axle->spring_spacing = 1.7;
  auto narrow = wheels();
  narrow.solid_rear_axle->spring_spacing = 0.8;
  REQUIRE(lean(narrow) > 1.2 * lean(wide));
}

TEST_CASE("A solid axle turns with the ground under its wheels", "[mujoco_f150]")
{
  // The front wheels stand on a side slope and the rear wheels on level ground.
  const double angle = degrees(6.0);
  auto plant = truck({}, twisted_ground(angle));
  run(plant, { .acceleration = full_brake }, 6.0);
  // The body leans between its axles.
  REQUIRE(roll(plant) > 0.2 * angle);
  REQUIRE(roll(plant) < 0.9 * angle);
  REQUIRE(std::abs(plant.rear_axle_roll()) < 0.15 * angle);
}

TEST_CASE("A solid axle needs a mass and a distance between its springs", "[mujoco_f150]")
{
  const auto axle = GENERATE(sim::SolidAxleParams{ .mass = 0.0, .spring_spacing = 1.1 },
    sim::SolidAxleParams{ .mass = 90.0, .spring_spacing = 0.0 });
  auto body = wheels();
  body.solid_rear_axle = axle;
  REQUIRE_THROWS_AS((MujocoAckermannPlant{ plant_params(), {}, {}, {}, body }), std::invalid_argument);
}

TEST_CASE("On ice, the motor of the F-150 turns the wheels no faster than its top speed", "[mujoco_f150]")
{
  auto plant = truck({}, {}, { .grip = 0.05 });
  run(plant, { .acceleration = 3.5 }, 20.0);
  const double top_speed = plant_params().longitudinal.max_speed;
  REQUIRE(plant.wheel_speed() < 1.02 * top_speed);
  REQUIRE(plant.wheel_speed() > 0.9 * top_speed);
}

TEST_CASE("In a hard turn at 14 m/s, the F-150 slides on dry ground, and tips with much more grip", "[mujoco_f150]")
{
  const auto rolls_over = [](double grip) {
    auto plant = truck({ .speed = 14.0 }, {}, { .grip = grip });
    for (int i = 0; i < 500; ++i) {
      plant.step({ .turn = 0.6 }, dt);
      if (plant.rolled_over()) { return true; }
    }
    return false;
  };
  REQUIRE_FALSE(rolls_over(1.0));
  REQUIRE(rolls_over(2.5));
}

TEST_CASE("The body of the F-150 leans as its vehicle file tells the estimator", "[mujoco_f150]")
{
  const auto& body = *shipped::f150().sprung_body;
  auto turning = truck({ .speed = 8.0 });
  run(turning, { .acceleration = cruise_drive, .turn = 0.12 }, 5.0);
  const double side_acceleration = turning.state().speed * turning.body_motion().angular_rate.z();
  REQUIRE(roll(turning) == Approx(body.roll_gradient * side_acceleration).epsilon(0.1));
  auto braking = truck({ .speed = 12.0 });
  run(braking, { .acceleration = -2.0 }, 3.0);
  REQUIRE(pitch(braking) == Approx(body.pitch_gradient * -braking.net_acceleration()).epsilon(0.1));
}

TEST_CASE("In a gentle drive, the F-150 goes where the axle model goes", "[mujoco_f150]")
{
  auto plant = truck({ .speed = 6.0 });
  sim::AckermannPlant axle_model{ plant_params(), { .speed = 6.0 } };
  for (int i = 0; i < 500; ++i) {
    const control::ControlInput command{ .acceleration = cruise_drive, .turn = 0.05 * std::sin(i * dt) };
    plant.step(command, dt);
    axle_model.step(command, dt);
  }
  REQUIRE(plant.state().x == Approx(axle_model.state().x).margin(0.3));
  REQUIRE(plant.state().y == Approx(axle_model.state().y).margin(0.3));
  REQUIRE(plant.state().yaw == Approx(axle_model.state().yaw).margin(0.03));
}
