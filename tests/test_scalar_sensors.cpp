#include <cmath>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "sim/scalar_sensor.hpp"

using Catch::Approx;

TEST_CASE("A scalar sensor gives no reading before one arrives", "[scalar_sensor]")
{
  sim::ScalarSensor sensor{ { .rate = 10.0, .latency = 0.05 }, {}, 1 };

  sensor.update(1.0, 0.0);

  CHECK_FALSE(sensor.latest(0.04).has_value());
  REQUIRE(sensor.latest(0.05).has_value());
  CHECK(sensor.latest(0.05)->value == 1.0);
}

TEST_CASE("A scalar sensor dates a reading at its arrival less the nominal latency", "[scalar_sensor]")
{
  sim::ScalarSensor sensor{ { .rate = 10.0, .latency = 0.05, .jitter = 0.02 }, {}, 1 };

  sensor.update(1.0, 0.0);
  const auto reading = sensor.latest(1.0);

  REQUIRE(reading.has_value());
  CHECK(reading->measured_at >= 0.0);
  CHECK(reading->measured_at <= 0.1);
}

TEST_CASE("A scalar sensor keeps its newest reading until a newer one arrives", "[scalar_sensor]")
{
  sim::ScalarSensor sensor{ { .rate = 10.0 }, {}, 1 };

  sensor.update(1.0, 0.0);
  sensor.update(2.0, 0.05);
  CHECK(sensor.latest(0.05)->value == 1.0);

  sensor.update(3.0, 0.1);
  CHECK(sensor.latest(0.1)->value == 3.0);
}

TEST_CASE("A scalar sensor adds its errors and states their steady deviation", "[scalar_sensor]")
{
  sim::ScalarSensor sensor{ { .rate = 10.0 }, { .white = 0.03, .bias = 0.04 }, 5 };

  sensor.update(1.0, 0.0);
  const auto reading = sensor.latest(0.0);

  REQUIRE(reading.has_value());
  CHECK(reading->value != 1.0);
  CHECK(reading->standard_deviation == Approx(0.05));
}

TEST_CASE("A scalar sensor with no rate gives no reading", "[scalar_sensor]")
{
  sim::ScalarSensor sensor{ { .rate = 0.0 }, {}, 1 };

  sensor.update(1.0, 0.0);

  CHECK_FALSE(sensor.latest(1.0).has_value());
}

TEST_CASE("A scalar sensor forgets its readings on reset", "[scalar_sensor]")
{
  sim::ScalarSensor sensor{ { .rate = 10.0 }, {}, 1 };
  sensor.update(1.0, 0.0);
  CHECK(sensor.latest(0.0).has_value());

  sensor.reset();

  CHECK_FALSE(sensor.latest(0.0).has_value());
}

TEST_CASE("Motor-speed wheel speed reads low as the tire grows with speed", "[scalar_sensor][wheel_speed]")
{
  const control::WheelSpeedSpec spec{ .tire_growth = 2e-4 };

  CHECK(sim::motor_wheel_speed(spec, 10.0) == Approx(10.0 / 1.02));
  CHECK(sim::motor_wheel_speed(spec, -10.0) == Approx(-10.0 / 1.02));
}

TEST_CASE("Motor-speed wheel speed reads zero below the least speed of a sensorless motor", "[scalar_sensor][wheel_speed]")
{
  const control::WheelSpeedSpec spec{ .min_speed = 0.3 };

  CHECK(sim::motor_wheel_speed(spec, 0.2) == 0.0);
  CHECK(sim::motor_wheel_speed(spec, -0.2) == 0.0);
  CHECK(sim::motor_wheel_speed(spec, 0.4) == Approx(0.4));
}

TEST_CASE("A compass heading moves with the drive of the motor", "[scalar_sensor][compass]")
{
  // The field of the motor current turns with the sign of the current: braking moves the heading the other way.
  constexpr double coupling = 0.05;

  CHECK(sim::compass_heading(0.3, coupling, 1.0) == Approx(0.35));
  CHECK(sim::compass_heading(0.3, coupling, -0.5) == Approx(0.275));
  CHECK(sim::compass_heading(std::numbers::pi - 0.01, coupling, 1.0) == Approx(-std::numbers::pi + 0.04));
}
