#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <numeric>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "control/imu_mount.hpp"
#include "shipped_vehicles.hpp"
#include "sim/ackermann_plant.hpp"
#include "sim/autopilot_plant.hpp"
#include "sim/mujoco_ackermann_plant.hpp"

using Catch::Approx;
using control::standard_gravity;
using control::SurfaceField;
using control::Terrain;
using sim::MujocoAckermannPlant;

namespace {

constexpr double dt{ 0.01 };
constexpr double full_brake{ -6.0 };

auto truck(const control::VehicleState& start = {}, const Terrain& terrain = {}, const SurfaceField& surface = {})
  -> MujocoAckermannPlant
{
  return { shipped::x_maxx().plant, start, terrain, surface };
}

auto mass() -> double { return shipped::x_maxx().plant.body.mass; }

template<typename Plant> void run(Plant& plant, const control::DriveCommand& command, double duration)
{
  for (double time = 0.0; time < duration - 0.5 * dt; time += dt) { plant.step(command, dt); }
}

auto total_load(const MujocoAckermannPlant& plant) -> double
{
  const auto loads = plant.wheel_loads();
  return std::accumulate(loads.begin(), loads.end(), 0.0);
}

auto degrees(double value) -> double { return value * std::numbers::pi / 180.0; }

// Level ground at `height`, from a grid.
auto level_at(double height) -> Terrain
{
  return { .samples = std::make_shared<control::HeightGrid>(control::HeightGrid{
             .origin_x = -50.0, .origin_y = -50.0, .spacing = 100.0, .columns = 2, .rows = 2, .heights = { height, height, height, height } }) };
}

// The first swing of a body on a spring and a damper, after its base moved by 1.
struct Swing
{
  double time{};
  double peak{};
};

auto swing_over_a_step(const control::SuspensionResponse& suspension) -> Swing
{
  const double natural = 2.0 * std::numbers::pi * suspension.frequency;
  const double ratio = suspension.damping / std::sqrt(1.0 - suspension.damping * suspension.damping);
  const double damped = natural * std::sqrt(1.0 - suspension.damping * suspension.damping);
  Swing swing;
  for (double time = 0.0; time < 1.0; time += 1e-3) {
    // The damper pushes the body when the base moves.
    const double place = 1.0
                         - std::exp(-suspension.damping * natural * time)
                             * (std::cos(damped * time) - ratio * std::sin(damped * time));
    if (place > swing.peak) { swing = { .time = time, .peak = place }; }
  }
  return swing;
}

auto hills() -> Terrain
{
  return { .hills = { { .x = 15.0, .y = 3.0, .height = 2.0, .radius = 10.0 },
             { .x = 40.0, .y = -4.0, .height = -2.0, .radius = 10.0 } } };
}

}// namespace

TEST_CASE("At rest, the wheels carry the weight, equal at the front and the rear", "[mujoco_plant]")
{
  auto plant = truck();
  run(plant, { .acceleration = full_brake }, 3.0);
  const auto loads = plant.wheel_loads();
  REQUIRE(total_load(plant) == Approx(mass() * standard_gravity).epsilon(0.001));
  // The center of mass of the X-Maxx is in the middle of the wheels.
  for (const double load : loads) { REQUIRE(load == Approx(total_load(plant) / 4.0).epsilon(0.01)); }
}

TEST_CASE("The body starts at its place at rest", "[mujoco_plant]")
{
  auto plant = truck({ .x = 3.0, .y = -2.0, .yaw = 0.5 });
  run(plant, { .acceleration = full_brake }, 3.0);
  REQUIRE(plant.state().x == Approx(3.0).margin(0.002));
  REQUIRE(plant.state().y == Approx(-2.0).margin(0.002));
  REQUIRE(plant.state().yaw == Approx(0.5).margin(0.001));
  REQUIRE(plant.body_motion().pose.translation().z() == Approx(0.0).margin(0.002));
}

TEST_CASE("The body moves on its springs with the frequency of the suspension", "[mujoco_plant]")
{
  auto plant = truck({}, level_at(0.0));
  run(plant, { .acceleration = full_brake }, 1.0);
  // The ground falls away by 1 cm: the wheels follow, and the body swings to its new place.
  plant.extend_terrain(level_at(-0.01));
  double lowest = 0.0;
  double time_of_lowest = 0.0;
  for (int i = 1; i <= 100; ++i) {
    plant.step({ .acceleration = full_brake }, dt);
    if (const double height = plant.body_motion().pose.translation().z(); height < lowest) {
      lowest = height;
      time_of_lowest = i * dt;
    }
  }
  const auto swing = swing_over_a_step(shipped::x_maxx().plant.chassis.suspension);
  REQUIRE(time_of_lowest == Approx(swing.time).margin(0.03));
  REQUIRE(lowest == Approx(-0.01 * swing.peak).epsilon(0.1));
  REQUIRE(plant.body_motion().pose.translation().z() == Approx(-0.01).margin(0.001));
}

TEST_CASE("With its brakes on, the truck stands on a slope", "[mujoco_plant]")
{
  const double slope = std::tan(degrees(20.0));
  const auto terrain = GENERATE_COPY(Terrain{ .grade_east = slope }, Terrain{ .grade_north = slope });
  auto plant = truck({}, terrain);
  run(plant, { .acceleration = full_brake }, 3.0);
  const auto start = plant.state();
  run(plant, { .acceleration = full_brake }, 20.0);
  REQUIRE(std::hypot(plant.state().x - start.x, plant.state().y - start.y) < 0.002);
}

TEST_CASE("Without brakes, the truck rolls back down a climb", "[mujoco_plant]")
{
  auto plant = truck({}, { .grade_east = 0.2 });
  run(plant, {}, 2.0);
  REQUIRE(plant.state().speed < -1.0);
  REQUIRE(plant.state().x < -1.0);
  REQUIRE(plant.wheel_speed() == Approx(plant.state().speed).epsilon(0.01));
}

TEST_CASE("On a slope past its grip, the braked truck slides back", "[mujoco_plant]")
{
  auto plant = truck({}, { .grade_east = 0.3 }, { .grip = 0.15 });
  run(plant, { .acceleration = full_brake }, 2.0);
  REQUIRE(plant.state().speed < -0.5);
}

TEST_CASE("On a side slope, the truck tips near the angle of its center of mass", "[mujoco_plant]")
{
  const auto most_tilt = [](double angle) {
    auto plant = truck({}, { .grade_north = std::tan(degrees(angle)) }, { .grip = 2.0 });
    double most = 0.0;
    for (int i = 0; i < 300; ++i) {
      plant.step({ .acceleration = full_brake }, dt);
      most = std::max(most, plant.tilt());
    }
    return most;
  };
  // atan(0.27 / 0.19) = 55° on stiff springs. The body leans and swings on soft springs, so it tips sooner.
  REQUIRE(most_tilt(42.0) < degrees(15.0));
  REQUIRE(most_tilt(54.0) > degrees(80.0));
}

TEST_CASE("Braking pitches the nose down by the wheel rate", "[mujoco_plant]")
{
  auto plant = truck({ .speed = 8.0 });
  run(plant, { .acceleration = -2.0 }, 1.5);
  const auto& params = shipped::x_maxx().plant;
  const auto& suspension = params.chassis.suspension;
  const double sprung_mass = mass() - 4.0 * sim::SprungWheelParams{}.wheel_mass;
  const double wheel_rate = 0.25 * sprung_mass * std::pow(2.0 * std::numbers::pi * suspension.frequency, 2);
  const double height = params.chassis.center_of_mass.translation().z();
  const double expected = mass() * -plant.net_acceleration() * height / (wheel_rate * 0.48 * 0.48);
  // Pitch is positive nose down.
  const double pitch = std::asin(-plant.body_motion().pose.linear()(2, 0));
  REQUIRE(pitch > 0.0);
  REQUIRE(pitch == Approx(expected).epsilon(0.2));
}

TEST_CASE("A turn to the left rolls the body to the right and loads the right wheels", "[mujoco_plant]")
{
  auto plant = truck({ .speed = 4.0 });
  run(plant, { .turn = 0.08 }, 1.5);
  const auto loads = plant.wheel_loads();
  const double body_left_up = plant.body_motion().pose.linear()(2, 1);
  REQUIRE(body_left_up > degrees(0.3));
  REQUIRE(loads[sim::front_right] > 1.1 * loads[sim::front_left]);
  REQUIRE(loads[sim::rear_right] > 1.1 * loads[sim::rear_left]);
}

TEST_CASE("In a turn past the limit of its center of mass, the truck rolls over, if its tires grip", "[mujoco_plant]")
{
  const auto most_tilt = [](double grip) {
    auto plant = truck({ .speed = 6.0 }, {}, { .grip = grip });
    double most = 0.0;
    for (int i = 0; i < 300; ++i) {
      plant.step({ .turn = 0.45 }, dt);
      most = std::max(most, plant.tilt());
    }
    return most;
  };
  REQUIRE(most_tilt(1.0) < degrees(15.0));
  REQUIRE(most_tilt(2.5) > degrees(60.0));
}

TEST_CASE("At low speed, the truck turns on the circle of its steering", "[mujoco_plant]")
{
  auto plant = truck({ .speed = 1.0 });
  run(plant, { .acceleration = 0.35, .turn = 0.2 }, 2.0);
  const double yaw_rate = plant.body_motion().angular_rate.z();
  REQUIRE(yaw_rate == Approx(plant.state().speed * std::tan(0.2) / 0.48).epsilon(0.05));
}

TEST_CASE("The truck coasts down by its rolling resistance and drag", "[mujoco_plant]")
{
  auto plant = truck({ .speed = 4.0 });
  run(plant, {}, 1.0);
  const double before = plant.state().speed;
  run(plant, {}, 1.0);
  const auto& params = shipped::x_maxx().plant;
  // The turning wheels add their share to the mass that slows.
  const double expected =
    control::road_load(params.body, 0.5 * (before + plant.state().speed), 0.0) / (1.0 + params.tires.wheel_inertia_ratio);
  REQUIRE(before - plant.state().speed == Approx(expected).epsilon(0.05));
}

TEST_CASE("The wheel speed is the speed of the truck when it coasts", "[mujoco_plant]")
{
  // The rolling resistance of ice is a third of that of the road.
  const auto surface = GENERATE(SurfaceField{}, SurfaceField{ .grip = 0.15, .drag = 0.33, .patches = {} });
  auto plant = truck({ .speed = 4.0 }, {}, surface);
  run(plant, {}, 1.0);
  REQUIRE(plant.wheel_speed() == Approx(plant.state().speed).epsilon(0.001));
}

TEST_CASE("In a gentle drive, the truck goes where the axle model goes", "[mujoco_plant]")
{
  auto plant = truck({ .speed = 3.0 });
  sim::AckermannPlant axle_model{ shipped::x_maxx().plant, { .speed = 3.0 } };
  for (int i = 0; i < 300; ++i) {
    const control::DriveCommand command{ .acceleration = 0.35, .turn = 0.05 * std::sin(i * dt * 2.0) };
    plant.step(command, dt);
    axle_model.step(command, dt);
  }
  REQUIRE(plant.state().x == Approx(axle_model.state().x).margin(0.15));
  REQUIRE(plant.state().y == Approx(axle_model.state().y).margin(0.1));
  REQUIRE(plant.state().yaw == Approx(axle_model.state().yaw).margin(0.03));
}

TEST_CASE("The IMU reads the acceleration of a turn, to the left", "[mujoco_plant]")
{
  auto plant = truck({ .speed = 3.0 });
  run(plant, { .acceleration = 0.35, .turn = 0.1 }, 2.0);
  const auto reading = control::to_base_link(plant.imu(), shipped::x_maxx().plant.chassis.imu, 0.0);
  REQUIRE(reading.lateral_acceleration == Approx(plant.state().speed * reading.yaw_rate).epsilon(0.05));
  REQUIRE(reading.yaw_rate > 0.5);
}

TEST_CASE("On a slope at rest, the IMU has the pull of gravity along the truck", "[mujoco_plant]")
{
  auto plant = truck({}, { .grade_east = 0.1 });
  run(plant, { .acceleration = full_brake }, 3.0);
  REQUIRE(plant.imu().longitudinal_gravity == Approx(-standard_gravity * std::sin(std::atan(0.1))).epsilon(0.001));
  REQUIRE(plant.imu().acceleration.norm() < 0.01);
}

TEST_CASE("On hills, the truck stays on the ground while its window follows", "[mujoco_plant]")
{
  const auto terrain = hills();
  auto plant = truck({ .speed = 4.0 }, terrain);
  double most = 0.0;
  for (int i = 0; i < 1500; ++i) {
    plant.step({ .acceleration = 0.35 + 2.0 * (4.0 - plant.state().speed) }, dt);
    const double height = plant.body_motion().pose.translation().z() - terrain.height(plant.state().x, plant.state().y);
    most = std::max(most, std::abs(height));
  }
  REQUIRE(plant.state().x > 50.0);
  REQUIRE(most < 0.03);
}

TEST_CASE("The window of the ground does not change the drive", "[mujoco_plant]")
{
  const auto end_of_drive = [](double half_size) {
    MujocoAckermannPlant plant{ shipped::x_maxx().plant, { .speed = 4.0 }, hills(), {}, { .ground = { .half_size = half_size } } };
    run(plant, { .acceleration = 0.4, .turn = 0.02 }, 6.0);
    return plant.state();
  };
  const auto small = end_of_drive(6.0);
  const auto large = end_of_drive(40.0);
  REQUIRE(small.x == Approx(large.x).margin(1e-6));
  REQUIRE(small.y == Approx(large.y).margin(1e-6));
}

TEST_CASE("A finer time step gives the same drive", "[mujoco_plant]")
{
  const auto end_of_drive = [](const sim::SprungWheelParams& wheels) {
    MujocoAckermannPlant plant{ shipped::x_maxx().plant, { .speed = 4.0 }, hills(), {}, wheels };
    run(plant, { .acceleration = 0.4, .turn = 0.02 }, 5.0);
    return plant.state();
  };
  const auto usual = end_of_drive({});
  const auto finer_time = end_of_drive({ .longest_time_step = 0.001 });
  REQUIRE(std::hypot(usual.x - finer_time.x, usual.y - finer_time.y) < 0.05);
}

TEST_CASE("Two equal trucks drive to the same bits", "[mujoco_plant]")
{
  const auto drive = [] {
    auto plant = truck({ .speed = 4.0 }, hills());
    run(plant, { .acceleration = 1.0, .turn = 0.1 }, 3.0);
    return std::vector{ plant.state().x, plant.state().y, plant.state().yaw, plant.state().speed };
  };
  REQUIRE(drive() == drive());
}

TEST_CASE("A truck that gets heavier drives on with its new weight", "[mujoco_plant]")
{
  auto plant = truck({ .speed = 3.0 });
  run(plant, { .acceleration = 0.35 }, 1.0);
  const auto before = plant.state();
  auto heavier = shipped::x_maxx().plant;
  heavier.body.mass += 2.0;
  plant.set_params(heavier);
  REQUIRE(plant.body_motion().pose.translation().x() == Approx(before.x));
  run(plant, { .acceleration = 0.35 }, 2.0);
  REQUIRE(total_load(plant) == Approx(heavier.body.mass * standard_gravity).epsilon(0.01));
  REQUIRE(plant.state().x > before.x + 4.0);
}

TEST_CASE("A displaced truck drives on from its new place", "[mujoco_plant]")
{
  auto plant = truck({ .speed = 3.0 });
  run(plant, { .acceleration = 0.35 }, 1.0);
  const auto before = plant.state();
  plant.displace(0.5, 0.1);
  REQUIRE(plant.state().y == Approx(before.y + 0.5).margin(0.01));
  REQUIRE(plant.state().yaw == Approx(before.yaw + 0.1).margin(0.001));
  REQUIRE(plant.state().speed == Approx(before.speed).margin(0.01));
  run(plant, { .acceleration = 0.35 }, 1.0);
  REQUIRE(plant.state().speed == Approx(before.speed).margin(0.2));
}

TEST_CASE("On ice, too much drive spins the wheels, and too much brake locks them", "[mujoco_plant]")
{
  auto plant = truck({ .speed = 3.0 }, {}, { .grip = 0.15 });
  run(plant, { .acceleration = 6.0 }, 1.0);
  REQUIRE(plant.wheel_speed() > plant.state().speed + 1.0);
  REQUIRE(plant.axle_contact_modes().rear == sim::ContactMode::spins);
  plant.reset({ .speed = 3.0 });
  run(plant, { .acceleration = full_brake }, 0.5);
  REQUIRE(plant.wheel_speed() == Approx(0.0).margin(0.05));
  REQUIRE(plant.axle_contact_modes().rear == sim::ContactMode::locks);
}

namespace {

// Drives until the truck rolls over or `duration` [s] is over.
auto rolls_over(MujocoAckermannPlant& plant, const control::DriveCommand& command, double duration) -> bool
{
  for (double time = 0.0; time < duration; time += dt) {
    plant.step(command, dt);
    if (plant.rolled_over()) { return true; }
  }
  return false;
}

auto rolls_over(MujocoAckermannPlant&& plant, const control::DriveCommand& command, double duration) -> bool
{
  return rolls_over(plant, command, duration);
}

}// namespace

TEST_CASE("A truck that tips over in a turn has rolled over, and one that slides has not", "[mujoco_plant]")
{
  REQUIRE(rolls_over(truck({ .speed = 6.0 }, {}, { .grip = 2.5 }), { .turn = 0.45 }, 3.0));
  REQUIRE_FALSE(rolls_over(truck({ .speed = 6.0 }, {}, { .grip = 1.0 }), { .turn = 0.45 }, 3.0));
}

TEST_CASE("A truck that stands on a steep side slope has not rolled over", "[mujoco_plant]")
{
  const auto on_side_slope = [](double angle) {
    return truck({}, { .grade_north = std::tan(degrees(angle)) }, { .grip = 2.0 });
  };
  REQUIRE_FALSE(rolls_over(on_side_slope(42.0), { .acceleration = full_brake }, 3.0));
  REQUIRE(rolls_over(on_side_slope(54.0), { .acceleration = full_brake }, 3.0));
}

TEST_CASE("A truck that crosses the edge of a steep slope has not rolled over", "[mujoco_plant]")
{
  // The ground under base_link turns by 50° within a wheelbase, and the body turns by less.
  const Terrain edge{ .samples = std::make_shared<control::HeightGrid>(control::HeightGrid{ .origin_x = -5.0,
                        .origin_y = -5.0,
                        .spacing = 5.0,
                        .columns = 3,
                        .rows = 3,
                        .heights = { 0.0, 0.0, -5.96, 0.0, 0.0, -5.96, 0.0, 0.0, -5.96 } }) };
  REQUIRE_FALSE(rolls_over(truck({ .x = -1.0, .speed = 0.5 }, edge), { .acceleration = 0.35 }, 2.0));
}

TEST_CASE("A reset puts a truck that rolled over on its wheels", "[mujoco_plant]")
{
  auto plant = truck({ .speed = 6.0 }, {}, { .grip = 2.5 });
  REQUIRE(rolls_over(plant, { .turn = 0.45 }, 3.0));
  plant.reset({});
  REQUIRE_FALSE(plant.rolled_over());
}

TEST_CASE("The same terrain again does not touch the truck", "[mujoco_plant]")
{
  const auto terrain = hills();
  auto plant = truck({ .speed = 4.0 }, terrain);
  run(plant, { .acceleration = 1.0, .turn = 0.1 }, 1.0);
  const Eigen::Vector3d velocity = plant.body_motion().velocity;
  plant.set_terrain(terrain);
  REQUIRE(plant.body_motion().velocity == velocity);
}

TEST_CASE("The body of the X-Maxx leans as its vehicle file tells the estimator", "[mujoco_plant]")
{
  const auto& body = shipped::x_maxx().sprung_body;
  REQUIRE(body.has_value());
  auto turning = truck({ .speed = 3.0 });
  run(turning, { .acceleration = 0.35, .turn = 0.12 }, 3.0);
  const auto turn = turning.body_motion();
  const double side_acceleration = turning.state().speed * turn.angular_rate.z();
  REQUIRE(std::asin(turn.pose.linear()(2, 1)) == Approx(body->roll_gradient * side_acceleration).epsilon(0.1));
  auto braking = truck({ .speed = 8.0 });
  run(braking, { .acceleration = -2.0 }, 1.5);
  const double pitch = std::asin(-braking.body_motion().pose.linear()(2, 0));
  REQUIRE(pitch == Approx(body->pitch_gradient * -braking.net_acceleration()).epsilon(0.1));
}

TEST_CASE("Behind a tuned autopilot, the truck holds the speed and the yaw rate of the setpoint", "[mujoco_plant]")
{
  const auto& params = shipped::x_maxx().plant;
  sim::AutopilotPlant plant{ truck({ .speed = 2.0 }), sim::tuned_autopilot(params, 4.0) };
  for (int i = 0; i < 1000; ++i) { plant.step({ .speed = 3.0, .yaw_rate = 0.4 }, dt); }
  REQUIRE(plant.state().speed == Approx(3.0).margin(0.1));
  REQUIRE(plant.body_motion().angular_rate.z() == Approx(0.4).margin(0.05));
}

TEST_CASE("On ice, the motor turns the wheels no faster than its top speed", "[mujoco_plant]")
{
  auto plant = truck({}, {}, { .grip = 0.05 });
  run(plant, { .acceleration = 6.0 }, 8.0);
  const double top_speed = shipped::x_maxx().plant.longitudinal.max_speed;
  REQUIRE(plant.wheel_speed() < 1.02 * top_speed);
  REQUIRE(plant.wheel_speed() > 0.9 * top_speed);
}

TEST_CASE("Wheels that turn uphill spin, also when the truck slides back faster than they turn", "[mujoco_plant]")
{
  auto plant = truck({}, { .grade_east = 0.3 }, { .grip = 0.15 });
  run(plant, { .acceleration = 1.6 }, 2.0);
  const double backward_speed = -plant.state().speed;
  REQUIRE(plant.wheel_speed() > 0.1);
  REQUIRE(plant.wheel_speed() < 0.9 * backward_speed);
  REQUIRE(plant.axle_contact_modes().front == sim::ContactMode::spins);
  REQUIRE(plant.axle_contact_modes().rear == sim::ContactMode::spins);
}

namespace {
constexpr auto reverse = control::TravelDirection::reverse;
}

TEST_CASE("Drive in reverse gear backs the truck up, to its top speed in reverse", "[mujoco_plant][reverse]")
{
  auto plant = truck();
  run(plant, { .acceleration = 1.5, .direction = reverse }, 5.0);
  const double top_speed = shipped::x_maxx().plant.longitudinal.max_reverse_speed;
  CHECK(plant.travel_direction() == reverse);
  CHECK(plant.state().x < -3.0);
  CHECK(plant.state().speed == Approx(-top_speed).epsilon(0.05));
  CHECK(plant.wheel_speed() == Approx(-top_speed).epsilon(0.05));
  CHECK(plant.applied_drive() < 0.0);
}

TEST_CASE("The brakes stop a truck that backs up, and hold it", "[mujoco_plant][reverse]")
{
  auto plant = truck({ .speed = -1.5 });
  run(plant, { .acceleration = full_brake, .direction = reverse }, 2.0);
  const double stopped_at = plant.state().x;
  run(plant, { .acceleration = full_brake, .direction = reverse }, 2.0);
  CHECK(plant.state().speed == Approx(0.0).margin(0.01));
  CHECK(plant.state().x == Approx(stopped_at).margin(0.005));
}

TEST_CASE("With its wheels to the left, a truck that backs up turns its nose to the right", "[mujoco_plant][reverse]")
{
  auto plant = truck();
  run(plant, { .acceleration = 1.0, .turn = 0.3, .direction = reverse }, 3.0);
  CHECK(plant.state().yaw < -0.3);
  CHECK(plant.state().y > 0.5);// the tail goes to the left
}

// The top speed is that of base_link. The front wheels and the outer wheels roll faster than it, on wider circles.
TEST_CASE("In a tight turn in reverse, the truck drives at its top speed in reverse", "[mujoco_plant][reverse]")
{
  auto plant = truck();
  run(plant, { .acceleration = 0.9, .turn = 0.4, .direction = reverse }, 8.0);
  CHECK(plant.state().speed == Approx(-shipped::x_maxx().plant.longitudinal.max_reverse_speed).epsilon(0.03));
}

TEST_CASE("On ice, too much drive in reverse spins the wheels backward, no faster than the top speed in reverse",
  "[mujoco_plant][reverse]")
{
  auto plant = truck({}, {}, { .grip = 0.05 });
  run(plant, { .acceleration = 6.0, .direction = reverse }, 1.0);
  const double top_speed = shipped::x_maxx().plant.longitudinal.max_reverse_speed;
  CHECK(plant.axle_contact_modes().rear == sim::ContactMode::spins);
  CHECK(plant.wheel_speed() < plant.state().speed - 0.1);
  CHECK(plant.wheel_speed() > -1.02 * top_speed);
}

TEST_CASE("In a gentle drive in reverse, the truck goes where the axle model goes", "[mujoco_plant][reverse]")
{
  const control::VehicleState start{ .speed = -1.2 };
  auto plant = truck(start);
  sim::AckermannPlant axle_model{ shipped::x_maxx().plant, start };
  const control::DriveCommand command{ .acceleration = 0.35, .turn = 0.1, .direction = reverse };
  run(plant, command, 4.0);
  run(axle_model, command, 4.0);
  REQUIRE(axle_model.state().x < -1.0);
  CHECK(plant.state().x == Approx(axle_model.state().x).epsilon(0.05));
  CHECK(plant.state().yaw == Approx(axle_model.state().yaw).epsilon(0.05));
}

TEST_CASE("On level ground, the truck speeds up in reverse as it does forward", "[mujoco_plant][reverse]")
{
  auto backward = truck();
  auto forward = truck();
  run(backward, { .acceleration = 1.0, .direction = reverse }, 1.5);
  run(forward, { .acceleration = 1.0 }, 1.5);
  REQUIRE(forward.state().speed > 0.7);
  CHECK(backward.state().speed == Approx(-forward.state().speed).epsilon(0.02));
}

TEST_CASE("The truck takes the reverse gear only when it stands", "[mujoco_plant][reverse]")
{
  auto plant = truck({ .speed = 3.0 });
  run(plant, { .acceleration = 2.0, .direction = reverse }, 0.5);
  CHECK(plant.travel_direction() == control::TravelDirection::forward);
  CHECK(plant.state().speed > 2.0);

  run(plant, { .acceleration = -3.0, .direction = reverse }, 2.0);
  run(plant, { .acceleration = 1.0, .direction = reverse }, 1.0);
  CHECK(plant.travel_direction() == reverse);
  CHECK(plant.state().speed < -0.3);
}
