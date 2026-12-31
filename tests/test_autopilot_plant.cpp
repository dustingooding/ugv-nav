#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

#include "control/chassis.hpp"
#include "control/guided_drive.hpp"
#include "control/vehicle_body.hpp"
#include "sim/ackermann_plant.hpp"
#include "sim/autopilot_plant.hpp"

using Catch::Approx;
using AutopilotPlant = sim::AutopilotPlant<sim::AckermannPlant>;

namespace {
constexpr double physics_dt = 0.01;

// Steps the plant with one guided command for `duration` [s], and gives the mean yaw rate over the last `window` [s].
auto drive(AutopilotPlant& plant, const control::GuidedCommand& command, double duration, double window = 1.0)
  -> double
{
  const auto steps = static_cast<int>(std::lround(duration / physics_dt));
  const auto window_steps = static_cast<int>(std::lround(window / physics_dt));
  double yaw_at_window{};
  double unwrapped_yaw = plant.state().yaw;
  double previous_yaw = plant.state().yaw;
  for (int step = 0; step < steps; ++step) {
    if (step == steps - window_steps) { yaw_at_window = unwrapped_yaw; }
    plant.step(command, physics_dt);
    unwrapped_yaw += std::remainder(plant.state().yaw - previous_yaw, 2.0 * std::numbers::pi);
    previous_yaw = plant.state().yaw;
  }
  return (unwrapped_yaw - yaw_at_window) / window;
}

auto tuned_plant(double cruise_speed) -> AutopilotPlant
{
  const sim::AckermannPlantParams params{};
  return AutopilotPlant{ sim::AckermannPlant{ params, {} }, sim::tuned_autopilot(params, cruise_speed) };
}
}// namespace

TEST_CASE("Autopilot plant: the speed target rises from the ground speed at most at the acceleration limit",
  "[autopilot_plant]")
{
  AutopilotPlant plant{ sim::AckermannPlant{ {}, {} }, sim::AutopilotParams{} };

  (void)drive(plant, { .speed = 5.0, .yaw_rate = 0.0 }, 1.0);

  CHECK(plant.desired_speed() == Approx(1.0).margin(0.021));
  CHECK(plant.state().speed < 1.0);
}

TEST_CASE("Autopilot plant: a tuned autopilot holds the commanded speed on flat ground", "[autopilot_plant]")
{
  auto plant = tuned_plant(8.0);
  plant.reset({ .speed = 0.0 });

  (void)drive(plant, { .speed = 6.0, .yaw_rate = 0.0 }, 20.0);

  CHECK(plant.state().speed == Approx(6.0).margin(0.1));
}

TEST_CASE("Autopilot plant: a tuned autopilot turns at the commanded yaw rate", "[autopilot_plant]")
{
  auto plant = tuned_plant(8.0);
  plant.reset({ .speed = 5.0 });

  const double yaw_rate = drive(plant, { .speed = 5.0, .yaw_rate = 0.3 }, 10.0);

  CHECK(yaw_rate == Approx(0.3).margin(0.02));
}

TEST_CASE("Autopilot plant: the yaw-rate target stays within the lateral acceleration limit", "[autopilot_plant]")
{
  auto plant = tuned_plant(8.0);
  plant.reset({ .speed = 10.0 });

  (void)drive(plant, { .speed = 10.0, .yaw_rate = 2.0 }, 3.0);

  // The autopilot takes the limit at the speed of its last loop period, which is close to the speed now.
  const double limit = 0.6 * control::standard_gravity / plant.state().speed;
  CHECK(plant.desired_turn_rate() <= 1.001 * limit);
  CHECK(plant.desired_turn_rate() > 0.5 * limit);
}

TEST_CASE("Autopilot plant: its loops run at the loop period of the autopilot", "[autopilot_plant]")
{
  AutopilotPlant plant{ sim::AckermannPlant{ {}, {} }, sim::AutopilotParams{} };
  const double fine_dt = 0.005;

  plant.step({ .speed = 5.0, .yaw_rate = 0.0 }, fine_dt);
  const double after_first_tick = plant.desired_speed();
  plant.step({ .speed = 5.0, .yaw_rate = 0.0 }, fine_dt);
  plant.step({ .speed = 5.0, .yaw_rate = 0.0 }, fine_dt);
  plant.step({ .speed = 5.0, .yaw_rate = 0.0 }, fine_dt);
  const double before_second_tick = plant.desired_speed();
  plant.step({ .speed = 5.0, .yaw_rate = 0.0 }, fine_dt);

  CHECK(after_first_tick == Approx(0.02));
  CHECK(before_second_tick == Approx(after_first_tick));
  CHECK(plant.desired_speed() == Approx(0.04));
}

TEST_CASE("Autopilot plant: a reset starts the loops again from the new state", "[autopilot_plant]")
{
  AutopilotPlant plant{ sim::AckermannPlant{ {}, {} }, sim::AutopilotParams{} };
  (void)drive(plant, { .speed = 5.0, .yaw_rate = 0.0 }, 2.0);

  plant.reset({ .speed = 3.0 });
  plant.step({ .speed = 5.0, .yaw_rate = 0.0 }, physics_dt);

  CHECK(plant.desired_speed() == Approx(3.02));
}

TEST_CASE("Autopilot plant: tuning sets the cruise throttle to the road load at cruise speed", "[autopilot_plant]")
{
  const sim::AckermannPlantParams params{};

  const auto tuned = sim::tuned_autopilot(params, 8.0);

  CHECK(tuned.cruise_speed == Approx(8.0));
  CHECK(tuned.cruise_throttle
        == Approx(control::road_load(params.body, 8.0, 0.0) / params.longitudinal.max_acceleration));
  CHECK(tuned.steering.ff
        == Approx(control::wheelbase(params.axles) / (8.0 * params.steering.max_steering_angle)));
}

TEST_CASE("Autopilot plant: tuning puts the crossover of each loop at half the bandwidth of its actuator lag",
  "[autopilot_plant]")
{
  const sim::AckermannPlantParams params{};
  const double cruise_speed = 8.0;

  const auto tuned = sim::tuned_autopilot(params, cruise_speed);

  const double speed_crossover = 1.0 / (2.0 * params.acceleration_time_constant);
  CHECK(tuned.speed.p * params.longitudinal.max_acceleration == Approx(speed_crossover));
  CHECK(tuned.speed.i == Approx(tuned.speed.p * speed_crossover / 4.0));
  const double design_speed = 0.5 * cruise_speed;
  const double yaw_rate_per_steering =
    design_speed * params.steering.max_steering_angle / control::wheelbase(params.axles);
  const double steering_crossover = 1.0 / (2.0 * params.steering_time_constant);
  CHECK(tuned.steering.i * yaw_rate_per_steering == Approx(steering_crossover));
  CHECK(tuned.steering.p / tuned.steering.i == Approx(params.steering_time_constant));
}

TEST_CASE("Autopilot plant: the autopilot holds the speed target within its cruise speed, as ArduRover clamps a guided "
          "speed to its default speed",
  "[autopilot_plant]")
{
  auto plant = tuned_plant(4.0);

  (void)drive(plant, { .speed = 9.0, .yaw_rate = 0.0 }, 15.0);

  CHECK(plant.desired_speed() == Approx(4.0));
  CHECK(plant.state().speed < 4.3);
}

TEST_CASE("Autopilot plant: after a target arrives, the autopilot stops the vehicle when no target arrives for the "
          "guided timeout",
  "[autopilot_plant]")
{
  auto plant = tuned_plant(8.0);
  plant.reset({ .speed = 5.0 });
  const control::GuidedCommand cruise{ .speed = 5.0, .yaw_rate = 0.0 };
  const double timeout = plant.params().guided_timeout;

  plant.command_arrived();
  (void)drive(plant, cruise, timeout - 0.1);
  CHECK(plant.desired_speed() == Approx(5.0).margin(0.1));

  (void)drive(plant, cruise, 0.2);
  CHECK(plant.target_timed_out());
  (void)drive(plant, cruise, 8.0);
  CHECK(plant.state().speed < 0.1);
}

TEST_CASE("Autopilot plant: targets that keep arriving keep the vehicle moving past the guided timeout",
  "[autopilot_plant]")
{
  auto plant = tuned_plant(8.0);
  plant.reset({ .speed = 5.0 });
  const control::GuidedCommand cruise{ .speed = 5.0, .yaw_rate = 0.0 };

  for (int cycle = 0; cycle < 200; ++cycle) {
    plant.command_arrived();
    (void)drive(plant, cruise, 0.05, 0.05);
  }

  CHECK_FALSE(plant.target_timed_out());
  CHECK(plant.state().speed == Approx(5.0).margin(0.3));
}
