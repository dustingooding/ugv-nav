#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <optional>

#include "control/ground_estimator.hpp"
#include "control/side_grip.hpp"
#include "control/terrain_aware_model.hpp"

using Catch::Approx;

namespace {
using AckermannEstimator = control::GroundEstimator<control::AckermannModel>;
using SkidSteerEstimator = control::GroundEstimator<control::SkidSteerModel>;

auto input_for(const control::VehicleState& state) -> control::ControlCycleInput
{
  return { .elapsed = 0.05, .estimate = control::exact_estimate(state, 0.0) };
}

// Two seconds of a slide in a turn that demands 1.8 m/s²: the IMU measures 1.0.
void slide_in_a_turn(AckermannEstimator& estimator)
{
  auto input = input_for({ .speed = 6.0 });
  input.imu = control::ImuReading{ .lateral_acceleration = 1.0, .yaw_rate = 0.3 };
  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(input, {}); }
}
}// namespace

TEST_CASE("Ground estimator says that the tires slide while they slide", "[ground_estimator]")
{
  control::GroundEstimatorConfig config;
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  CHECK_FALSE(estimator.estimate().sliding);

  slide_in_a_turn(estimator);

  CHECK(estimator.estimate().sliding);
}

TEST_CASE("Ground estimator forgets the ground at a reset", "[ground_estimator]")
{
  control::GroundEstimatorConfig config;
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  slide_in_a_turn(estimator);
  REQUIRE(estimator.estimate().grip.value() < 2.0);

  estimator.reset();

  CHECK(estimator.estimate().grip.value() == Approx(8.8));
  CHECK_FALSE(estimator.estimate().readings.grip.has_value());
}

TEST_CASE("Ground estimator keeps the grip that it learned when another setting changes", "[ground_estimator]")
{
  control::GroundEstimatorConfig config;
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  slide_in_a_turn(estimator);
  const double learned = estimator.estimate().grip.value();

  config.speed_sensing_tolerance = 0.1;
  estimator.set_config(config);

  CHECK(estimator.estimate().grip.value() == learned);
}

namespace {
// Holds 2 m/s against `load` for `cycles` cycles: the drive takes exactly the load, which the bicycle model does not know.
void drive_against_load(AckermannEstimator& estimator, double load, int cycles)
{
  const auto input = input_for({ .speed = 2.0 });
  for (int cycle = 0; cycle < cycles; ++cycle) { estimator.update(input, { .acceleration = load, .turn = 0.0 }); }
}
}// namespace

TEST_CASE("Ground estimator reads the road load it learned, once the estimate has settled",
  "[ground_estimator][disturbance][reading]")
{
  auto config = control::GroundEstimatorConfig{};
  config.disturbance_time_constant = 0.5;
  AckermannEstimator estimator{ control::AckermannModel{}, config };

  drive_against_load(estimator, 1.0, 10);
  CHECK_FALSE(estimator.estimate().readings.resistance.has_value());

  drive_against_load(estimator, 1.0, 200);
  const auto reading = estimator.estimate().readings.resistance;
  REQUIRE(reading.has_value());
  CHECK(reading->value == Approx(1.0).margin(0.05));
}

TEST_CASE("The road load reading is as uncertain as the grade, the speed and the model",
  "[ground_estimator][disturbance][reading]")
{
  auto config = control::GroundEstimatorConfig{};
  config.disturbance_time_constant = 0.5;
  config.grade_tolerance = 0.01;
  config.resistance_model_tolerance = 0.05;
  config.speed_sensing_tolerance = 0.0;
  AckermannEstimator estimator{ control::AckermannModel{}, config };

  drive_against_load(estimator, 1.0, 200);

  const auto reading = estimator.estimate().readings.resistance;
  REQUIRE(reading.has_value());
  CHECK(reading->tolerance == Approx(std::hypot(control::standard_gravity * 0.01, 0.05)));
}

namespace {
constexpr double stated_grade_deviation{ 0.04 };

auto on_uncertain_slope(const control::VehicleState& state) -> control::ControlCycleInput
{
  auto input = input_for(state);
  input.estimate.slope = control::GroundSlope{
    .covariance = stated_grade_deviation * stated_grade_deviation * Eigen::Matrix2d::Identity()
  };
  return input;
}
}// namespace

TEST_CASE("The road load reading is as uncertain as the grade that the estimate states",
  "[ground_estimator][disturbance][reading]")
{
  auto config = control::GroundEstimatorConfig{};
  config.disturbance_time_constant = 0.5;
  config.grade_tolerance = 0.01;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  const auto input = on_uncertain_slope({ .speed = 2.0 });

  for (int cycle = 0; cycle < 200; ++cycle) { estimator.update(input, {}); }

  const auto reading = estimator.estimate().readings.resistance;
  REQUIRE(reading.has_value());
  CHECK(reading->tolerance >= control::standard_gravity * stated_grade_deviation);
}

TEST_CASE("The grip reading is as uncertain as the grade that the estimate states", "[ground_estimator][grip][reading]")
{
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  config.grade_tolerance = 0.01;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  auto input = on_uncertain_slope({ .speed = 6.0 });
  input.imu = control::ImuReading{ .longitudinal_acceleration = 0.0, .lateral_acceleration = 1.0, .yaw_rate = 0.3 };

  estimator.update(input, {});

  const auto reading = estimator.estimate().readings.grip;
  REQUIRE(reading.has_value());
  CHECK(reading->tolerance >= control::standard_gravity * stated_grade_deviation);
}

TEST_CASE("Ground estimator gives the grip reading of the last observation with the IMU and attitude tolerances",
  "[ground_estimator][grip][reading]")
{
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  config.acceleration_tolerance = 0.05;
  config.grade_tolerance = 0.01;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  control::VehicleState state{ .speed = 6.0 };
  auto input = input_for(state);
  input.imu = control::ImuReading{ .longitudinal_acceleration = 0.0, .lateral_acceleration = 1.0, .yaw_rate = 0.3 };

  estimator.update(input, {});

  const auto reading = estimator.estimate().readings.grip;
  REQUIRE(reading.has_value());
  CHECK(reading->tolerance >= std::hypot(0.05, control::standard_gravity * 0.01) - 1e-9);
}

TEST_CASE("Ground estimator learns the grip from a measured slide", "[ground_estimator][grip]")
{
  // A turn at 0.3 rad/s at 6 m/s demands 1.8 m/s² from the tires. The IMU measures only 1.0: a slide.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto input = input_for(state);
    input.imu = control::ImuReading{ .longitudinal_acceleration = 0.0, .lateral_acceleration = 1.0, .yaw_rate = 0.3 };
    estimator.update(input, {});
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += 0.3 * dt;
  }

  CHECK(estimator.estimate().grip.value() == Approx(1.0).margin(0.1));
}

namespace {
// Corners at 0.3 rad/s at 6 m/s, which demands 1.8 m/s², for two seconds. The IMU measures 1.5 m/s² across, with the
// stated deviation of its lateral acceleration.
auto grip_after_cornering_shortfall(double lateral_deviation) -> double
{
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto input = input_for(state);
    input.imu = control::ImuReading{ .longitudinal_acceleration = 0.0,
      .lateral_acceleration = 1.5,
      .yaw_rate = 0.3,
      .deviations = { .lateral_acceleration = lateral_deviation } };
    estimator.update(input, {});
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += 0.3 * dt;
  }
  return estimator.estimate().grip.value();
}
}// namespace

TEST_CASE("Ground estimator takes a cornering shortfall beyond its threshold for a slide when the IMU states no noise",
  "[ground_estimator][grip]")
{
  CHECK(grip_after_cornering_shortfall(0.0) < 2.0);
}

TEST_CASE("Ground estimator does not take a cornering shortfall that the stated IMU noise explains for a slide",
  "[ground_estimator][grip]")
{
  CHECK(grip_after_cornering_shortfall(0.12) == Approx(8.8));
}

// Whether the tires slide at 6 m/s while the yaw rate rises through 0.3 rad/s at 1.5 rad/s². The lateral
// acceleration is 0.1 s later than the gyro, and `missing` [m/s²] of the cornering is lost.
auto slides_as_the_turn_builds(double missing) -> bool
{
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double speed = 6.0;
  constexpr double yaw_rate = 0.3;
  constexpr double yaw_acceleration = 1.5;
  constexpr double lag = 0.1;
  auto input = input_for({ .speed = speed });
  input.imu = control::ImuReading{ .lateral_acceleration = speed * (yaw_rate - lag * yaw_acceleration) - missing,
    .yaw_rate = yaw_rate,
    .yaw_acceleration = yaw_acceleration,
    .lateral_lag = lag };
  estimator.update(input, {});
  return estimator.estimate().sliding;
}

TEST_CASE("Ground estimator does not take a side slope that its estimate is unsure of for a slide",
  "[ground_estimator][grip]")
{
  // The truck stands on a side slope. The estimate gives the slope too steep, by 0.4 m/s² of its pull.
  const auto slides = [](double slope_deviation) {
    AckermannEstimator estimator{ control::AckermannModel{}, { .grip = { .nominal = 8.8 } } };
    auto input = input_for({ .speed = 0.2 });
    input.estimate.slope =
      control::GroundSlope{ .covariance = slope_deviation * slope_deviation * Eigen::Matrix2d::Identity() };
    input.imu = control::ImuReading{ .lateral_acceleration = -0.4, .lateral_gravity = -1.0 };
    estimator.update(input, {});
    return estimator.estimate().sliding;
  };

  CHECK(slides(0.0));
  CHECK_FALSE(slides(0.05));
}

TEST_CASE("Ground estimator compares the cornering with the yaw rate at the time of the lateral acceleration",
  "[ground_estimator][grip]")
{
  CHECK_FALSE(slides_as_the_turn_builds(0.0));
  CHECK(slides_as_the_turn_builds(0.7));
}

TEST_CASE("Ground estimator does not take a steering that the gyro follows for a slide while the acceleration lags",
  "[ground_estimator][grip]")
{
  // The yaw rate rises from zero with the steering at 3 m/s² per s, and the lateral acceleration is 0.1 s later.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double speed = 6.0;
  constexpr double lag = 0.1;
  constexpr double yaw_rate = 0.06;
  constexpr double yaw_acceleration = 0.5;
  const double wheelbase = control::AckermannModel{}.wheelbase;
  auto input = input_for({ .speed = speed });
  input.turn = control::Reading{ .value = std::atan(yaw_rate * wheelbase / speed) };
  input.imu = control::ImuReading{ .lateral_acceleration = speed * (yaw_rate - lag * yaw_acceleration),
    .yaw_rate = yaw_rate,
    .yaw_acceleration = yaw_acceleration,
    .lateral_lag = lag };

  estimator.update(input, {});

  CHECK_FALSE(estimator.estimate().sliding);
}

TEST_CASE("Ground estimator learns the grip from an understeering slide, where the steering asks more than the gyro turns",
  "[ground_estimator][grip]")
{
  // Steered at 0.25 rad at 6 m/s, the demand is about 3.8 m/s² of cornering. The tires deliver 1.0, and the yaw follows
  // them.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  constexpr double delivered_yaw_rate = 1.0 / 6.0;
  control::VehicleState state{ .speed = 6.0 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto input = input_for(state);
    input.turn = control::Reading{ .value = 0.25 };
    input.imu =
      control::ImuReading{ .longitudinal_acceleration = 0.0, .lateral_acceleration = 1.0, .yaw_rate = delivered_yaw_rate };
    estimator.update(input, {});
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += delivered_yaw_rate * dt;
  }

  CHECK(estimator.estimate().grip.value() == Approx(1.0).margin(0.1));
}

TEST_CASE("Ground estimator learns the grip from understeer at low speed, where the cornering shortfall is small",
  "[ground_estimator][grip]")
{
  // At 1.2 m/s, steered at 0.5 rad, the gyro turns at a third of the rate that the steering demands. Only 0.1 m/s² of
  // cornering is missing, but the tires are at their grip: they pass the 1 m/s² of drive that the IMU measures.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  constexpr double gyro_yaw_rate = 0.08;
  control::VehicleState state{ .speed = 1.2 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto input = input_for(state);
    const control::ControlInput command{ .acceleration = 1.2, .turn = 0.5 };
    input.turn = control::Reading{ .value = 0.5 };
    input.imu = control::ImuReading{ .longitudinal_acceleration = 1.0,
      .lateral_acceleration = state.speed * gyro_yaw_rate,
      .yaw_rate = gyro_yaw_rate };
    estimator.update(input, command);
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += gyro_yaw_rate * dt;
  }

  CHECK(estimator.estimate().grip.value() == Approx(1.0).margin(0.1));
}

TEST_CASE("Ground estimator does not take its steering model's error for a slide", "[ground_estimator][grip]")
{
  // The true wheelbase is 15% longer than the model wheelbase. The steering demands 15% more cornering than the gyro
  // shows.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  const control::AckermannModel model{};
  AckermannEstimator estimator{ model, config };
  constexpr double dt = 0.05;
  constexpr double steering = 0.25;
  control::VehicleState state{ .speed = 6.0 };
  const double gyro_yaw_rate = state.speed * std::tan(steering) / (1.15 * model.wheelbase);
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto input = input_for(state);
    input.turn = control::Reading{ .value = steering };
    input.imu = control::ImuReading{ .longitudinal_acceleration = 0.0,
      .lateral_acceleration = state.speed * gyro_yaw_rate,
      .yaw_rate = gyro_yaw_rate };
    estimator.update(input, {});
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += gyro_yaw_rate * dt;
  }

  CHECK(estimator.estimate().grip.value() == Approx(8.8));
}

TEST_CASE("Ground estimator does not take a steering reading within its stated deviation for understeer",
  "[ground_estimator][grip]")
{
  // The steering sensor reads 0.05 rad more than the wheels turn and states that deviation. The gyro shows the true
  // turn.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  const control::AckermannModel model{};
  AckermannEstimator estimator{ model, config };
  constexpr double dt = 0.05;
  constexpr double steering = 0.1;
  constexpr double sensor_error = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  const double yaw_rate = state.speed * std::tan(steering) / model.wheelbase;
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto input = input_for(state);
    input.turn = control::Reading{ .value = steering + sensor_error, .standard_deviation = sensor_error };
    input.imu = control::ImuReading{ .longitudinal_acceleration = 0.0,
      .lateral_acceleration = state.speed * yaw_rate,
      .yaw_rate = yaw_rate };
    estimator.update(input, {});
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += yaw_rate * dt;
  }

  CHECK(estimator.estimate().grip.value() == Approx(8.8));
}

TEST_CASE("Ground estimator does not take a gyro that turns against a steering reading near zero for understeer",
  "[ground_estimator][grip]")
{
  // The steering sensor reads −0.05 rad and states that deviation: the wheels can point straight ahead. The vehicle
  // turns gently to the left.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  const control::AckermannModel model{};
  AckermannEstimator estimator{ model, config };
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  constexpr double yaw_rate = 0.05;
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto input = input_for(state);
    input.turn = control::Reading{ .value = -0.05, .standard_deviation = 0.05 };
    input.imu = control::ImuReading{ .longitudinal_acceleration = 0.0,
      .lateral_acceleration = state.speed * yaw_rate,
      .yaw_rate = yaw_rate };
    estimator.update(input, {});
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += yaw_rate * dt;
  }

  CHECK(estimator.estimate().grip.value() == Approx(8.8));
}

namespace {
// Drives straight ahead for two seconds with a demand of 2.5 m/s². The IMU measures 1.0, and the wheels read
// `wheel_lead` faster than the ground.
auto grip_after_straight_drive(double wheel_lead) -> double
{
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 3.0 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto input = input_for(state);
    const control::ControlInput command{ .acceleration = 2.5, .turn = 0.0 };
    input.turn = control::Reading{ .value = 0.0 };
    input.wheel_speed = control::Reading{ .value = state.speed + wheel_lead };
    input.imu = control::ImuReading{ .longitudinal_acceleration = 1.0, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };
    estimator.update(input, command);
    state.x += state.speed * dt;
    state.speed += 1.0 * dt;
  }
  return estimator.estimate().grip.value();
}
}// namespace

TEST_CASE("Ground estimator learns the grip from its wheels spinning faster than the ground",
  "[ground_estimator][grip]")
{
  CHECK(grip_after_straight_drive(1.5) == Approx(1.0).margin(0.1));
}

TEST_CASE("Ground estimator does not take wheel-speed noise for a slip", "[ground_estimator][grip]")
{
  CHECK(grip_after_straight_drive(0.1) == Approx(8.8));
}

TEST_CASE("Ground estimator compares the wheel speed with the estimate at the time of the estimate",
  "[ground_estimator][grip]")
{
  // The estimate is 0.3 s old while the vehicle speeds up at 2 m/s². The wheels roll without slip, so their fresh
  // reading leads the old speed by 0.6 m/s.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  constexpr double acceleration = 2.0;
  constexpr double estimate_age = 0.3;
  const auto speed_at = [](double time) { return 3.0 + acceleration * time; };
  for (int cycle = 0; cycle < 40; ++cycle) {
    const double time = 1.0 + dt * cycle;
    const control::VehicleState estimated{ .speed = speed_at(time - estimate_age) };
    auto input = input_for(estimated);
    input.estimate.valid_at = time - estimate_age;
    input.time = time;
    const control::ControlInput command{ .acceleration = acceleration, .turn = 0.0 };
    input.turn = control::Reading{ .value = 0.0, .measured_at = time };
    input.wheel_speed = control::Reading{ .value = speed_at(time), .measured_at = time };
    input.imu = control::ImuReading{ .longitudinal_acceleration = acceleration, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };
    estimator.update(input, command);
  }

  CHECK(estimator.estimate().grip.value() == Approx(8.8));
}

namespace {
constexpr double slip_test_stiffness = 27.0;
constexpr double slip_test_ice = 1.47;
constexpr double slip_test_drive = 1.1;

// Drives straight ahead for half a second. The wheels slip as a brush-model tire that passes 1.1 m/s² on ice, far below
// its peak. The IMU reads `imu_drive`, and the drive sensor (if any) reads `measured`.
auto grip_after_slipping_on_ice(double imu_drive,
  std::optional<control::DriveMeasurement> measured,
  double speed_tolerance = 0.0,
  double speed_deviation = 0.0,
  double wheel_inertia_ratio = 0.0) -> double
{
  auto config = control::GroundEstimatorConfig{};
  config.wheel_inertia_ratio = wheel_inertia_ratio;
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  config.speed_sensing_tolerance = speed_tolerance;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  const double slip_ratio = (1.0 - std::cbrt(1.0 - slip_test_drive / slip_test_ice)) * 3.0 * slip_test_ice
                            / (control::standard_gravity * slip_test_stiffness);
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 3.0 };
  for (int cycle = 0; cycle < 10; ++cycle) {
    auto input = input_for(state);
    const control::ControlInput command{ .acceleration = slip_test_drive, .turn = 0.0 };
    input.turn = control::Reading{ .value = 0.0 };
    input.wheel_speed =
      control::Reading{ .value = state.speed * (1.0 + slip_ratio), .standard_deviation = speed_deviation };
    input.estimate.speed_variance = speed_deviation * speed_deviation;
    input.drive = measured;
    input.imu = control::ImuReading{ .longitudinal_acceleration = imu_drive, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };
    estimator.update(input, command);
    state.x += state.speed * dt;
    state.speed += slip_test_drive * dt;
  }
  return estimator.estimate().grip.value();
}
}// namespace

TEST_CASE("Ground estimator reads the slip of driven wheels against their own speed, as tires slip",
  "[ground_estimator][grip]")
{
  // While driving, the slip of a tire is the lead of the wheel over the ground, as a fraction of the wheel speed.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dry = 7.0;
  constexpr double drive = 2.4;
  const double slip_ratio =
    (1.0 - std::cbrt(1.0 - drive / dry)) * 3.0 * dry / (control::standard_gravity * slip_test_stiffness);
  const control::VehicleState state{ .speed = 3.0 };
  auto input = input_for(state);
  const control::ControlInput command{ .acceleration = drive, .turn = 0.0 };
  input.turn = control::Reading{ .value = 0.0 };
  input.wheel_speed = control::Reading{ .value = state.speed / (1.0 - slip_ratio) };
  input.drive = control::DriveMeasurement{ .value = drive, .tolerance = 0.0 };
  input.imu = control::ImuReading{ .longitudinal_acceleration = drive, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };

  estimator.update(input, command);

  CHECK(estimator.estimate().grip.value() == Approx(dry).epsilon(0.02));
}

namespace {
// On ice an F-150 at 5 m/s passes 1.0 m/s² along. Its wheels turn `lead` faster than the ground.
auto slides_on_ice(double lead,
  const control::Reading& wheels,
  std::optional<control::WheelScale> scale = {},
  double speed = 5.0,
  double drive = 1.0) -> bool
{
  control::GroundEstimatorConfig config{ .grip = { .nominal = 8.8, .tire_stiffness = 27.0, .slip_min_drive = 0.2 } };
  config.peak_slip_margin = 1.3;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  auto input = input_for({ .speed = speed });
  input.estimate.wheel_scale = scale;
  input.imu = control::ImuReading{ .longitudinal_acceleration = drive };
  input.wheel_speed = wheels;
  input.wheel_speed->value = speed + lead;
  estimator.update(input, { .acceleration = drive });
  return estimator.estimate().sliding;
}
}// namespace

TEST_CASE("Ground estimator takes wheels past the peak of their tires for a slide, below the slip threshold",
  "[ground_estimator][grip]")
{
  // The peak for 1.0 m/s² is at a slip ratio of 3 · 1.0 / (9.81 · 27) = 0.011, which is 0.06 m/s.
  CHECK(slides_on_ice(0.30, {}));
  CHECK_FALSE(slides_on_ice(0.05, {}));
}

TEST_CASE("Ground estimator does not take the stated errors of the two speeds for tires past their peak",
  "[ground_estimator][grip]")
{
  CHECK_FALSE(slides_on_ice(0.30, { .standard_deviation = 0.1 }));
  CHECK_FALSE(slides_on_ice(0.30, { .scale_deviation = 0.02 }));
}

TEST_CASE("Ground estimator does not take an error of the state estimate at a crawl for tires past their peak",
  "[ground_estimator][grip]")
{
  CHECK_FALSE(slides_on_ice(0.18, {}, {}, 0.14));
}

TEST_CASE("Ground estimator does not take a speed difference under a light drive for tires past their peak",
  "[ground_estimator][grip]")
{
  CHECK_FALSE(slides_on_ice(0.30, {}, {}, 5.0, 0.05));
}

TEST_CASE("Ground estimator corrects the wheel speed with the scale error that the state estimator learned",
  "[ground_estimator][grip]")
{
  const control::Reading wheels{ .scale_deviation = 0.02 };
  // The wheels read 2% too much and spin.
  CHECK(slides_on_ice(0.40, wheels, control::WheelScale{ .error = 0.02, .deviation = 0.003 }));
  // The scale error explains the whole difference.
  CHECK_FALSE(slides_on_ice(0.40, wheels, control::WheelScale{ .error = 0.08, .deviation = 0.003 }));
}

namespace {
// Holds 3 m/s on dry ground for 5 s, with a light drive. The tires hardly slip, but the wheel speed reads 2% high.
auto after_wheel_scale_error(double scale_deviation) -> control::GroundEstimate
{
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double drive = 0.4;
  const control::VehicleState state{ .speed = 3.0 };
  auto input = input_for(state);
  input.turn = control::Reading{ .value = 0.0 };
  input.wheel_speed = control::Reading{ .value = 1.02 * state.speed, .scale_deviation = scale_deviation };
  input.drive = control::DriveMeasurement{ .value = drive, .tolerance = 0.0 };
  input.imu = control::ImuReading{ .longitudinal_acceleration = 0.0, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };
  for (int cycle = 0; cycle < 100; ++cycle) { estimator.update(input, { .acceleration = drive, .turn = 0.0 }); }
  return estimator.estimate();
}
}// namespace

TEST_CASE("Ground estimator does not read a scale error that the wheel speed states as low grip",
  "[ground_estimator][grip]")
{
  const AckermannEstimator untouched{ control::AckermannModel{}, { .grip = { .nominal = 8.8 } } };
  const double start = untouched.estimate().grip.value();

  CHECK(after_wheel_scale_error(0.0).grip.value() < 0.5 * start);
  CHECK(after_wheel_scale_error(0.02).grip.value() >= start);
}

TEST_CASE("Ground estimator does not read a scale error that the wheel speed states as a slide",
  "[ground_estimator][grip]")
{
  AckermannEstimator estimator{ control::AckermannModel{}, { .grip = { .nominal = 8.8 } } };
  const control::VehicleState state{ .speed = 10.0 };
  auto input = input_for(state);
  input.imu = control::ImuReading{};
  // 0.9 m/s fast: more than the threshold of 0.2 m/s and 5% of the speed, and less than three deviations of 4%.
  input.wheel_speed = control::Reading{ .value = 10.9 };
  estimator.update(input, {});
  CHECK(estimator.estimate().sliding);

  input.wheel_speed->scale_deviation = 0.04;
  estimator.update(input, {});
  CHECK_FALSE(estimator.estimate().sliding);
}

TEST_CASE("Ground estimator does not read for grip the slip of a vehicle that turns faster than its slip reading allows",
  "[ground_estimator][grip]")
{
  // A skid-steer turns with opposite forces on its sides. Their slips do not show the net drive.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  config.slip_max_yaw_rate = 0.2;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dry = 7.0;
  constexpr double drive = 2.4;
  constexpr double yaw_rate = 0.5;
  const double slip_ratio =
    (1.0 - std::cbrt(1.0 - drive / dry)) * 3.0 * dry / (control::standard_gravity * slip_test_stiffness);
  const control::VehicleState state{ .speed = 3.0 };
  auto input = input_for(state);
  const control::ControlInput command{ .acceleration = drive, .turn = 0.0 };
  input.wheel_speed = control::Reading{ .value = state.speed / (1.0 - slip_ratio) };
  input.drive = control::DriveMeasurement{ .value = drive, .tolerance = 0.0 };
  input.imu = control::ImuReading{
    .longitudinal_acceleration = drive, .lateral_acceleration = state.speed * yaw_rate, .yaw_rate = yaw_rate
  };

  estimator.update(input, command);

  CHECK(estimator.estimate().grip.value() == Approx(8.8));
}

TEST_CASE("Ground estimator learns the grip from wheels slipping more than a measured drive explains, before they slide",
  "[ground_estimator][grip]")
{
  // From the IMU and the load model, the drive is 0.5. The drive sensor measures 1.1.
  const double grip = grip_after_slipping_on_ice(0.5, control::DriveMeasurement{ .value = 1.1, .tolerance = 0.02 });

  CHECK(grip == Approx(slip_test_ice).epsilon(0.02));
}

TEST_CASE("Ground estimator does not count the part of the motor drive that spins up the wheels as a force of the tires",
  "[ground_estimator][grip]")
{
  // The tires pass 1.1 and the truck accelerates by 1.1. The motor also turns the wheels faster, for 20% of the mass.
  constexpr double wheel_inertia_ratio = 0.2;
  const control::DriveMeasurement motor{ .value = 1.1 + wheel_inertia_ratio * 1.1, .tolerance = 0.02 };

  CHECK(grip_after_slipping_on_ice(1.1, motor, 0.0, 0.0, wheel_inertia_ratio) == Approx(slip_test_ice).epsilon(0.02));
  CHECK(grip_after_slipping_on_ice(1.1, motor) > 1.2 * slip_test_ice);
}

namespace {
constexpr double slip_test_mud = 3.97;

// Drives straight ahead for a second on mud, whose rolling resistance slows the wheels and not the body. The tires pass
// the drive of the motor or the brake less that resistance, and slip as brush-model tires. A wheel that rolls free reads
// the ground speed, so its reading leaves out the slip that passes the resistance.
auto grip_after_rolling_on_mud(double motor_drive, bool rolling_resistance_in_wheels, double air_drag = 0.0) -> double
{
  constexpr double rolling_resistance = 0.73;// [m/s²]
  constexpr double linear_slip = 1.0 / (control::standard_gravity * slip_test_stiffness);
  auto config = control::GroundEstimatorConfig{};
  config.rolling_resistance_in_wheels = rolling_resistance_in_wheels;
  config.air_drag = air_drag;
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  const double force = motor_drive - rolling_resistance;
  const double slip = std::copysign(
    (1.0 - std::cbrt(1.0 - std::abs(force) / slip_test_mud)) * 3.0 * slip_test_mud * linear_slip, force);
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  for (int cycle = 0; cycle < 20; ++cycle) {
    auto input = input_for(state);
    input.turn = control::Reading{ .value = 0.0 };
    input.wheel_speed = control::Reading{ .value = state.speed * (1.0 + slip + rolling_resistance * linear_slip) };
    input.drive = control::DriveMeasurement{ .value = motor_drive, .tolerance = 0.02 };
    const double net = force - air_drag * state.speed * state.speed;
    input.imu = control::ImuReading{ .longitudinal_acceleration = net, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };
    estimator.update(input, { .acceleration = motor_drive });
    state.x += state.speed * dt;
    state.speed += net * dt;
  }
  return estimator.estimate().grip.value();
}
}// namespace

TEST_CASE("Ground estimator reads light braking against the rolling resistance of the wheels without a false low grip",
  "[ground_estimator][grip]")
{
  CHECK(grip_after_rolling_on_mud(-0.7, true) > 0.8 * slip_test_mud);
  CHECK(grip_after_rolling_on_mud(-0.7, false) < 0.5 * slip_test_mud);
}

TEST_CASE("Ground estimator reads the grip of a hard drive or brake that also carries the rolling resistance of the wheels",
  "[ground_estimator][grip]")
{
  const double motor_drive = GENERATE(-2.2, 3.7);
  CHECK(grip_after_rolling_on_mud(motor_drive, true) == Approx(slip_test_mud).epsilon(0.05));
  CHECK(grip_after_rolling_on_mud(motor_drive, true, 0.01) == Approx(slip_test_mud).epsilon(0.05));
}

TEST_CASE("Ground estimator does not read for grip a slip its speed sensors' noise could explain",
  "[ground_estimator][grip]")
{
  // Ground and wheel speeds each within 0.2 m/s. At 3 m/s that hides a slip ratio of more than 10%.
  const auto measured = control::DriveMeasurement{ .value = 1.1, .tolerance = 0.02 };

  CHECK(grip_after_slipping_on_ice(slip_test_drive, measured, 0.2) == Approx(8.8));
}

TEST_CASE("Ground estimator does not read for grip a slip that the stated deviations of its speeds could explain",
  "[ground_estimator][grip]")
{
  const auto measured = control::DriveMeasurement{ .value = 1.1, .tolerance = 0.02 };

  CHECK(grip_after_slipping_on_ice(slip_test_drive, measured, 0.0, 0.15) == Approx(8.8));
}

TEST_CASE("Ground estimator without a drive measurement reads the slip only within the wide tolerance of the drive it infers",
  "[ground_estimator][grip]")
{
  // The inferred drive is correct, but its tolerance is too large to show the bend of the tire curve.
  CHECK(grip_after_slipping_on_ice(slip_test_drive, std::nullopt) == Approx(8.8));
}

TEST_CASE("Ground estimator counts only the braking the IMU measured, not what it commanded, when learning the grip from a slide",
  "[ground_estimator][grip]")
{
  // Hard braking on ice into a turn: 3 m/s² commanded, 1 m/s² measured, and 0.5 m/s² of the 1.8 m/s² cornering.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto input = input_for(state);
    const control::ControlInput command{ .acceleration = -3.0, .turn = 0.3 };
    input.imu = control::ImuReading{ .longitudinal_acceleration = -1.0, .lateral_acceleration = 0.5, .yaw_rate = 0.3 };
    estimator.update(input, command);
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += 0.3 * dt;
  }

  CHECK(estimator.estimate().grip.value() == Approx(std::hypot(1.0, 0.5)).margin(0.1));
}

namespace {
using TerrainSkidSteerEstimator = control::GroundEstimator<control::TerrainAwareModel<control::SkidSteerModel>>;

// The estimator's copy of a skid-steer on two sides 1.2 m apart with 1.2 m patches.
auto side_layout() -> control::SideGripLayout
{
  return { .chassis = { .center_of_mass = control::pose_at(0.0, 0.0, 0.45),
             .inertia = Eigen::Vector3d{ 90.0, 146.0, 200.0 }.asDiagonal(),
             .imu = control::pose_at(0.3, 0.0, 0.7) },
    .sides = {},
    .mass = 600.0,
    .cornering_stiffness = 18.0 };
}

auto side_grip_config(double grip) -> control::GroundEstimatorConfig
{
  control::GroundEstimatorConfig config;
  config.longitudinal = { .max_acceleration = 4.0, .max_deceleration = 4.0, .max_speed = 4.0 };
  config.grip = { .nominal = grip };
  config.side_grip = side_layout();
  return config;
}

// Mud under the skid-steer: μ about 0.4, and a rolling resistance of 0.34 that takes 3.3 m/s² to hold speed.
constexpr double mud_rolling_resistance = 0.34;

auto mud_model() -> control::TerrainAwareModel<control::SkidSteerModel>
{
  return { .kinematics = {},
    .terrain = {},
    .body = { .mass = 600.0, .rolling_resistance = mud_rolling_resistance, .drag_area = 0.0, .traction_coefficient = 0.405 },
    .grade_trend = {} };
}
}// namespace

TEST_CASE("Ground estimator of a skid-steer that understeers on mud learns the grip that its outer side uses, not its lateral "
          "acceleration",
  "[ground_estimator][grip][side_grip]")
{
  // The sides yaw the body at 0.3 rad/s of the 0.8 rad/s that they ask for: the outer side is at its grip. It passes
  // its share of the drive that holds speed and works against the scrub of the inner side.
  TerrainSkidSteerEstimator estimator{ mud_model(), side_grip_config(0.9 * control::standard_gravity) };
  const double hold = mud_rolling_resistance * control::standard_gravity;
  const double speed = 2.0;
  const double yaw_rate = 0.3;
  auto input = input_for({ .speed = speed });
  const control::ControlInput command{ .acceleration = hold, .turn = 0.8 };
  input.turn = control::Reading{ .value = 0.8 };
  input.imu = control::ImuReading{ .lateral_acceleration = speed * yaw_rate, .yaw_rate = yaw_rate };

  estimator.update(input, command);

  const double outer_side_grip = control::grip_at_side_limit(side_layout(), { hold, speed * yaw_rate }, { .speed = speed, .yaw_rate = yaw_rate });
  CHECK(outer_side_grip > 1.2 * std::hypot(hold, speed * yaw_rate));
  CHECK(estimator.estimate().grip.value() == Approx(outer_side_grip).epsilon(0.02));
}

TEST_CASE("Ground estimator of a skid-steer in a yaw reversal on ice learns the grip that its sides use to yaw the body, not the "
          "small force of its path",
  "[ground_estimator][grip][side_grip]")
{
  // The sides ask for -0.083 rad/s. The body still turns at -0.042 rad/s and yaws up at -1.2 rad/s², which is all
  // that the grip of the sides gives. The path still curves the old way.
  SkidSteerEstimator estimator{ control::SkidSteerModel{}, side_grip_config(0.9 * control::standard_gravity) };
  const double speed = 3.7;
  const double gyro = -0.042;
  const double yaw_acceleration = -1.2;
  const double lateral = 0.06;
  auto input = input_for({ .speed = speed });
  const control::ControlInput command{ .acceleration = 0.0, .turn = -0.083 };
  input.turn = control::Reading{ .value = -0.083 };
  input.imu = control::ImuReading{ .lateral_acceleration = lateral, .yaw_rate = gyro, .yaw_acceleration = yaw_acceleration };

  estimator.update(input, command);

  const double side_grip = control::grip_at_side_limit(
    side_layout(), { 0.0, lateral }, { .speed = speed, .yaw_rate = gyro, .yaw_acceleration = yaw_acceleration });
  CHECK(side_grip > 3.0 * std::abs(lateral));
  CHECK(estimator.estimate().grip.value() == Approx(side_grip).epsilon(0.02));
}

namespace {
// A skid-steer that reads the slip of its sides against a drive sensor. A side slips as a fraction of its own speed.
auto side_slip_config() -> control::GroundEstimatorConfig
{
  auto config = side_grip_config(0.9 * control::standard_gravity);
  config.speed_driven = true;
  config.grip.tire_stiffness = 13.5;
  config.slip_ratio_tolerance = 0.0005;
  config.slip_reference_floor = 0.0;
  config.slip_min_speed = 0.1;
  return config;
}

// The side speed at which a side at `speed` passes `drive` and uses `used` of its grip: the brush slip ratio
// (side − ground) / side.
auto side_speed_for(double speed, double drive, double used) -> double
{
  const double excess = 3.0 * (1.0 - std::cbrt(1.0 - used)) / used;
  const double ratio = excess * drive / (control::standard_gravity * 13.5);
  return speed / (1.0 - ratio);
}
}// namespace

TEST_CASE("Ground estimator of a skid-steer at a crawl reads the slip of its sides as a fraction of the side speed",
  "[ground_estimator][grip][side_grip]")
{
  // At 0.5 m/s the sides pass 1.5 m/s² at 3/4 of a grip of 2.0 m/s².
  SkidSteerEstimator estimator{ control::SkidSteerModel{}, side_slip_config() };
  const double speed = 0.5;
  const double drive = 1.5;
  auto input = input_for({ .speed = speed });
  const control::ControlInput command{ .acceleration = drive, .turn = 0.0 };
  input.wheel_speed = control::Reading{ .value = side_speed_for(speed, drive, 0.75) };
  input.drive = control::DriveMeasurement{ .value = drive, .tolerance = 0.05 };
  input.imu = control::ImuReading{ .longitudinal_acceleration = drive };

  estimator.update(input, command);

  CHECK(estimator.estimate().grip.value() == Approx(2.0).epsilon(0.1));
}

TEST_CASE("Ground estimator of a skid-steer at rest reads no grip from the slip of its sides, which grip with no slip until they "
          "slide",
  "[ground_estimator][grip][side_grip]")
{
  auto config = side_slip_config();
  config.grip.initial = 1.5;
  SkidSteerEstimator estimator{ control::SkidSteerModel{}, config };
  // The body creeps 0.1 mm/s past the stopped sides, as at the start of a launch.
  auto input = input_for({ .speed = 1e-4 });
  const control::ControlInput command{ .acceleration = -0.6, .turn = 0.0 };
  input.wheel_speed = control::Reading{ .value = 0.0 };
  input.drive = control::DriveMeasurement{ .value = -0.6, .tolerance = 0.05 };
  input.imu = control::ImuReading{};

  estimator.update(input, command);

  CHECK(estimator.estimate().grip.value() == Approx(1.5));
}

namespace {
// A skid-steer at rest whose side motors push against each other, as a speed drive does when it holds a small turn
// against the scrub of the ground. Static friction holds the sides. The body neither moves nor turns.
void hold_with_opposed_sides(SkidSteerEstimator& estimator, int cycles)
{
  const control::SideDrives drives{ .left = -1.5, .right = 1.5 };
  auto input = input_for({ .speed = 0.005 });
  input.turn = control::Reading{ .value = 0.0002 };
  input.wheel_speed = control::Reading{ .value = 0.005 };
  input.drive = control::DriveMeasurement{ .value = drives.left + drives.right, .tolerance = 0.05, .sides = drives };
  input.imu = control::ImuReading{};
  for (int cycle = 0; cycle < cycles; ++cycle) { estimator.update(input, { .acceleration = 0.0, .turn = 0.0002 }); }
}
}// namespace

TEST_CASE("Ground estimator of a skid-steer at rest reads no grip from forces on the sides that static friction holds",
  "[ground_estimator][grip][side_grip]")
{
  auto config = side_slip_config();
  config.grip.initial = 1.5;
  SkidSteerEstimator estimator{ control::SkidSteerModel{}, config };

  hold_with_opposed_sides(estimator, 20);

  CHECK(estimator.estimate().grip.value() == Approx(1.5));
}

TEST_CASE("Ground estimator of a skid-steer at rest raises its caution with time while static friction holds its sides",
  "[ground_estimator][grip][side_grip]")
{
  auto config = side_slip_config();
  config.grip.initial = 1.5;
  config.grip.caution_rate = 0.5;
  SkidSteerEstimator estimator{ control::SkidSteerModel{}, config };

  constexpr int cycles = 20;
  hold_with_opposed_sides(estimator, cycles);

  CHECK(estimator.estimate().grip.value() == Approx(1.5 + 0.5 * cycles * 0.05));
}

TEST_CASE("Ground estimator of a skid-steer whose sides spin under a body at rest learns the grip from the acceleration",
  "[ground_estimator][grip][side_grip]")
{
  SkidSteerEstimator estimator{ control::SkidSteerModel{}, side_slip_config() };
  auto input = input_for({ .speed = 0.0 });
  const control::ControlInput command{ .acceleration = 2.0, .turn = 0.0 };
  input.wheel_speed = control::Reading{ .value = 0.6 };
  input.imu = control::ImuReading{ .longitudinal_acceleration = 0.3 };

  estimator.update(input, command);

  CHECK(estimator.estimate().grip.value() == Approx(0.3).epsilon(0.05));
}

TEST_CASE("Ground estimator of a skid-steer with a torque sensor on each side motor learns the grip from the forces of the halves "
          "of the side patches",
  "[ground_estimator][grip][side_grip]")
{
  // The sides yaw the body at 0.3 rad/s of the 0.8 rad/s that they ask for: they are at their grip. The motors show
  // how hard each side works: the outer side drives against the scrub, the inner side brakes against it.
  auto config = side_grip_config(0.9 * control::standard_gravity);
  config.speed_driven = true;
  SkidSteerEstimator estimator{ control::SkidSteerModel{}, config };
  const double speed = 1.0;
  const double yaw_rate = 0.3;
  const control::SideDrives drives{ .left = -0.3, .right = 0.9 };
  auto input = input_for({ .speed = speed });
  const control::ControlInput command{ .acceleration = 0.6, .turn = 0.8 };
  input.turn = control::Reading{ .value = 0.8 };
  input.drive = control::DriveMeasurement{ .value = drives.left + drives.right, .tolerance = 0.05, .sides = drives };
  input.imu = control::ImuReading{ .longitudinal_acceleration = 0.0, .lateral_acceleration = speed * yaw_rate, .yaw_rate = yaw_rate };

  estimator.update(input, command);

  const double halves = control::hardest_half_force(side_layout(),
    { .drives = drives, .lateral = speed * yaw_rate, .yaw_rate = yaw_rate })
                          .norm();
  CHECK(estimator.estimate().grip.value() == Approx(halves).epsilon(0.02));
}

TEST_CASE("Ground estimator of a skid-steer whose sides spin on ice learns the grip from the acceleration, which the speed-driven "
          "sides can push past the commanded drive",
  "[ground_estimator][grip]")
{
  // The drive holds the side speed ahead of the ground speed after the command drops, so the sides keep pushing.
  auto config = side_grip_config(0.9 * control::standard_gravity);
  config.speed_driven = true;
  SkidSteerEstimator estimator{ control::SkidSteerModel{}, config };
  auto input = input_for({ .speed = 1.4 });
  const control::ControlInput command{ .acceleration = 0.1, .turn = 0.0 };
  input.wheel_speed = control::Reading{ .value = 1.9 };
  input.imu = control::ImuReading{ .longitudinal_acceleration = 1.0 };

  estimator.update(input, command);

  CHECK(estimator.estimate().grip.value() == Approx(1.0).epsilon(0.05));
}

TEST_CASE("Ground estimator of speed-driven sides learns the road load from the drive that its sensor reads, while the speed "
          "follows the plan",
  "[ground_estimator][disturbance]")
{
  // Mud takes 3.3 m/s² to hold speed, and the model knows only the dry rolling resistance. The sides hold the planned
  // speed, so the speed shows no load. The drive sensor reads the force that the sides pass.
  auto config = side_grip_config(0.4 * control::standard_gravity);
  config.speed_driven = true;
  const control::VehicleBody dry{ .mass = 600.0, .rolling_resistance = 0.06, .drag_area = 0.0, .traction_coefficient = 0.9 };
  TerrainSkidSteerEstimator estimator{ { .kinematics = {}, .terrain = {}, .body = dry, .grade_trend = {} }, config };
  const double hold = mud_rolling_resistance * control::standard_gravity;
  const double speed = 2.0;
  auto input = input_for({ .speed = speed });
  input.drive = control::DriveMeasurement{ .value = hold, .tolerance = 0.05 };
  input.imu = control::ImuReading{};

  for (int cycle = 0; cycle < 100; ++cycle) { estimator.update(input, { .acceleration = 0.1, .turn = 0.0 }); }

  CHECK(estimator.estimate().resistance == Approx(hold - 0.06 * control::standard_gravity).epsilon(0.05));
}

TEST_CASE("Ground estimator of a skid-steer learns the fraction of the commanded yaw rate that the body turns",
  "[ground_estimator][turn_response]")
{
  control::GroundEstimatorConfig config;
  config.turn_response = { .time_constant = 0.5, .min_yaw_rate = 0.05, .least_response = 0.1 };
  SkidSteerEstimator estimator{ control::SkidSteerModel{ .track_width = 1.2, .max_side_speed = 4.0 }, config };
  auto input = input_for({ .speed = 2.0 });
  input.turn = control::Reading{ .value = 0.8 };
  input.imu = control::ImuReading{ .yaw_rate = 0.24 };

  for (int cycle = 0; cycle < 100; ++cycle) { estimator.update(input, { .acceleration = 0.0, .turn = 0.8 }); }

  CHECK(estimator.estimate().turn_response == Approx(0.3).margin(0.02));
}

namespace {
// One control cycle at 3 m/s, driving 2.4 m/s² straight ahead with wheels that slip as tires on 7 m/s² of grip. The
// steering unwinds: the body slows its yaw at `yaw_acceleration`, a force that the steered axle supplies.
auto grip_after_slip_while_yaw_slows(control::DrivenAxles driven_axles, double yaw_acceleration) -> double
{
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  config.axle_grip = control::AxleGripLayout{};
  config.axle_grip->drivetrain.driven_axles = driven_axles;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dry = 7.0;
  constexpr double drive = 2.4;
  const double slip_ratio =
    (1.0 - std::cbrt(1.0 - drive / dry)) * 3.0 * dry / (control::standard_gravity * slip_test_stiffness);
  const control::VehicleState state{ .speed = 3.0 };
  auto input = input_for(state);
  const control::ControlInput command{ .acceleration = drive, .turn = 0.0 };
  input.turn = control::Reading{ .value = 0.0 };
  input.wheel_speed = control::Reading{ .value = state.speed / (1.0 - slip_ratio) };
  input.drive = control::DriveMeasurement{ .value = drive, .tolerance = 0.0 };
  input.imu = control::ImuReading{ .longitudinal_acceleration = drive,
    .lateral_acceleration = 0.0,
    .yaw_rate = 0.0,
    .yaw_acceleration = yaw_acceleration };

  estimator.update(input, command);

  return estimator.estimate().grip.value();
}
}// namespace

TEST_CASE("Ground estimator reads no grip from the wheel slip while the steered axle, which the wheel speed includes, corners harder "
          "than it drives",
  "[ground_estimator][grip]")
{
  // A tire that slides sideways does not roll along its heading, so its wheel speed shows a slip that is not there.
  CHECK(grip_after_slip_while_yaw_slows(control::DrivenAxles::all, -4.0) == Approx(8.8));
  CHECK(grip_after_slip_while_yaw_slows(control::DrivenAxles::front, -4.0) == Approx(8.8));
}

TEST_CASE("Ground estimator reads the grip from the wheel slip of an unsteered driven axle while the steered axle corners",
  "[ground_estimator][grip]")
{
  CHECK(grip_after_slip_while_yaw_slows(control::DrivenAxles::rear, -4.0) == Approx(7.0).epsilon(0.02));
}

TEST_CASE("Ground estimator reads the grip from the wheel slip while the steered axle drives harder than it corners",
  "[ground_estimator][grip]")
{
  CHECK(grip_after_slip_while_yaw_slows(control::DrivenAxles::all, -0.1) == Approx(7.0).epsilon(0.02));
}

TEST_CASE("Ground estimator counts the slip of one estimate once, however many cycles use it",
  "[ground_estimator][grip]")
{
  // The estimate is new every fourth cycle, as from a receiver that loses fixes. It states a speed deviation of
  // 0.04 m/s, and each fix reads 0.03 m/s slow: within its noise for the fixes of three seconds. The wheels roll
  // without slip. Counted once per cycle, each fix would count four times, and the noise would seem four times
  // smaller.
  auto config = control::GroundEstimatorConfig{};
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  constexpr double acceleration = 1.5;
  constexpr double speed_deviation = 0.04;
  // Slowly, below the reference floor of the slip ratio, so the ratio is the speed difference.
  const auto speed_at = [](double time) { return 0.8 + 0.05 * time; };
  for (int cycle = 0; cycle < 60; ++cycle) {
    const double time = dt * cycle;
    const int fix = cycle / 4;
    const double fix_time = dt * 4 * fix;
    constexpr double error = -0.03;
    const control::VehicleState estimated{ .speed = speed_at(fix_time) + error };
    auto input = input_for(estimated);
    input.estimate.valid_at = fix_time;
    input.estimate.speed_variance = speed_deviation * speed_deviation;
    input.time = time;
    const control::ControlInput command{ .acceleration = acceleration, .turn = 0.0 };
    input.turn = control::Reading{ .value = 0.0, .measured_at = time };
    input.wheel_speed = control::Reading{ .value = speed_at(time), .measured_at = time };
    input.drive = control::DriveMeasurement{ .value = acceleration, .tolerance = 0.05, .measured_at = time };
    input.imu = control::ImuReading{ .longitudinal_acceleration = acceleration, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };
    estimator.update(input, command);
  }

  CHECK(estimator.estimate().grip.value() > 6.0);
}

TEST_CASE("Ground estimator reads no small slip while the wheels aid the speed of the estimate",
  "[ground_estimator][grip]")
{
  control::GroundEstimatorConfig config;
  config.grip.nominal = 8.8;
  config.grip.initial = 2.0;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  const auto reads_grip = [&](bool wheels_aid) {
    AckermannEstimator estimator{ control::AckermannModel{}, config };
    auto input = input_for({ .speed = 4.0 });
    input.estimate.wheels_aid = wheels_aid;
    input.imu = control::ImuReading{ .longitudinal_acceleration = slip_test_drive };
    input.wheel_speed = control::Reading{ .value = 4.05 };
    input.drive = control::DriveMeasurement{ .value = slip_test_drive };
    estimator.update(input, { .acceleration = slip_test_drive, .turn = 0.0 });
    const auto reading = estimator.estimate().readings.grip;
    return reading and not reading->least;
  };

  CHECK(reads_grip(false));
  CHECK_FALSE(reads_grip(true));
}

TEST_CASE("Ground estimator keeps the grip and forgets the road load when the vehicle backs up",
  "[ground_estimator][reverse]")
{
  control::GroundEstimatorConfig config;
  config.grip.nominal = 8.8;
  config.disturbance_time_constant = 0.5;
  config.axle_grip = control::AxleGripLayout{};
  AckermannEstimator estimator{ control::AckermannModel{}, config };
  drive_against_load(estimator, 1.0, 40);
  slide_in_a_turn(estimator);
  const double grip = estimator.estimate().grip.value();
  REQUIRE(grip < 2.0);
  REQUIRE(estimator.estimate().resistance > 0.5);

  estimator.set_travel_direction(control::TravelDirection::reverse);

  CHECK(estimator.estimate().grip.value() == grip);
  CHECK(estimator.estimate().resistance == 0.0);
  CHECK_FALSE(estimator.estimate().readings.resistance.has_value());
  CHECK(control::wheelbase(estimator.config().axle_grip->axles) < 0.0);
  estimator.set_config(config);
  CHECK(control::wheelbase(estimator.config().axle_grip->axles) < 0.0);
}
