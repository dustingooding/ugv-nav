#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/state_estimate.hpp"
#include "control/wheel_speed_motion.hpp"

using Catch::Approx;

namespace {
constexpr double sample_dt = 0.02;

auto make_motion() -> control::WheelSpeedMotion
{
  return control::WheelSpeedMotion{ { .derivative_time_constant = 0.1,
    .slip_threshold = 0.3,
    .slip_ratio_threshold = 0.1,
    .noise_deviations = 3.0,
    .max_age = 0.2 } };
}

auto estimate_at(double speed, double valid_at) -> control::StateEstimate
{
  auto estimate = control::exact_estimate({ .speed = speed }, valid_at);
  estimate.valid_at = valid_at;
  return estimate;
}

// Wheel speed readings of a vehicle that speeds up at `acceleration` from 3 m/s for two seconds.
void add_ramp(control::WheelSpeedMotion& motion, double acceleration, double lead = 0.0)
{
  for (int step = 0; step <= 100; ++step) {
    const double time = sample_dt * step;
    motion.add({ .value = 3.0 + acceleration * time + lead, .measured_at = time });
  }
}
}// namespace

TEST_CASE("Wheel speed gives no motion before two readings", "[wheel_motion]")
{
  auto motion = make_motion();
  motion.add({ .value = 3.0, .measured_at = 0.0 });

  CHECK_FALSE(motion.motion(estimate_at(3.0, 0.0), 0.0).has_value());
}

TEST_CASE("Wheel speed gives the acceleration along the body from its change", "[wheel_motion]")
{
  auto motion = make_motion();
  add_ramp(motion, 2.0);

  const auto result = motion.motion(estimate_at(7.0, 2.0), 0.0);

  REQUIRE(result.has_value());
  CHECK(result->longitudinal_acceleration == Approx(2.0).epsilon(0.01));
}

TEST_CASE("Wheel speed gives the acceleration across the body as the wheel speed times the yaw rate", "[wheel_motion]")
{
  auto motion = make_motion();
  add_ramp(motion, 0.0);

  const auto result = motion.motion(estimate_at(3.0, 2.0), 0.5);

  REQUIRE(result.has_value());
  CHECK(result->lateral_acceleration == Approx(1.5));
}

TEST_CASE("Wheel speed gives no motion while the wheels spin against the estimate", "[wheel_motion]")
{
  auto motion = make_motion();
  add_ramp(motion, 2.0, 1.5);

  CHECK_FALSE(motion.motion(estimate_at(7.0, 2.0), 0.0).has_value());
}

TEST_CASE("Wheel speed compares with the estimate at the time of the estimate", "[wheel_motion]")
{
  // The estimate is 0.3 s old while the vehicle speeds up at 2 m/s²: the newest wheel speed leads it by 0.6 m/s.
  auto motion = make_motion();
  add_ramp(motion, 2.0);

  CHECK(motion.motion(estimate_at(3.0 + 2.0 * 1.7, 1.7), 0.0).has_value());
}

TEST_CASE("Wheel speed gives no motion when its newest reading is too old at the time of the estimate", "[wheel_motion]")
{
  // The readings stop at 2 s, as below the speed floor of a sensorless motor controller.
  auto motion = make_motion();
  add_ramp(motion, 2.0);

  CHECK_FALSE(motion.motion(estimate_at(7.0, 3.0), 0.0).has_value());
}

TEST_CASE("Wheel speed forgets its readings on reset", "[wheel_motion]")
{
  auto motion = make_motion();
  add_ramp(motion, 0.0);

  motion.reset();

  CHECK_FALSE(motion.motion(estimate_at(3.0, 2.0), 0.0).has_value());
}
