#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include <Eigen/Geometry>

#include "estimation/slope_estimator.hpp"

using Catch::Approx;

namespace {

constexpr double imu_period{ 0.005 };
constexpr double tilt_deviation{ 0.003 };// [rad]
constexpr double velocity_deviation{ 0.03 };// [m/s]

// The attitude of a body at heading `yaw`, its nose up by `climb` and its left side up by `left_up` [rad].
auto attitude(double yaw, double climb, double left_up = 0.0) -> Eigen::Matrix3d
{
  return (Eigen::AngleAxisd{ yaw, Eigen::Vector3d::UnitZ() } * Eigen::AngleAxisd{ -climb, Eigen::Vector3d::UnitY() }
          * Eigen::AngleAxisd{ left_up, Eigen::Vector3d::UnitX() })
    .toRotationMatrix();
}

// A vehicle that drives at `speed` along the axis of `ground`, with its body at `body`.
auto driving(const Eigen::Matrix3d& ground, const Eigen::Matrix3d& body, double speed) -> estimation::BaseLinkState
{
  estimation::BaseLinkState state{ .attitude = body, .velocity = speed * ground.col(0) };
  state.covariance.diagonal() << Eigen::Vector3d::Constant(tilt_deviation * tilt_deviation),
    Eigen::Vector3d::Constant(velocity_deviation * velocity_deviation);
  return state;
}

auto accelerating(double longitudinal, double lateral = 0.0) -> control::ImuReading
{
  return { .longitudinal_acceleration = longitudinal, .lateral_acceleration = lateral };
}

// `steps` equal readings, long enough for the deflection and the trend to settle.
void settle(estimation::SlopeEstimator& estimator,
  const estimation::BaseLinkState& state,
  const control::ImuReading& motion,
  int steps = 400)
{
  for (int step = 0; step < steps; ++step) { estimator.update(state, motion, imu_period); }
}

auto params() -> estimation::SlopeParams
{
  return { .suspension = { .pitch_gradient = 0.01, .roll_gradient = 0.02, .frequency = 3.0, .damping = 0.35 } };
}

}// namespace

TEST_CASE("Slope estimator: at rest the attitude of the body gives the slope", "[slope]")
{
  const auto body = attitude(0.7, 0.05);
  const auto state = driving(body, body, 0.0);
  estimation::SlopeEstimator estimator{ params() };

  settle(estimator, state, accelerating(0.0));

  const auto slope = estimator.slope(state);
  CHECK(slope.along(0.7) == Approx(std::tan(0.05)));
  CHECK(slope.across(0.7) == Approx(0.0).margin(1e-9));
}

TEST_CASE("Slope estimator: it states the uncertainty of the attitude and of the suspension", "[slope]")
{
  const auto body = attitude(0.0, 0.0);
  const auto state = driving(body, body, 0.0);
  estimation::SlopeEstimator estimator{ params() };

  settle(estimator, state, accelerating(0.0));

  const double expected = std::hypot(tilt_deviation, params().least_deflection_deviation);
  CHECK(estimator.slope(state).deviation_along(0.0) == Approx(expected).epsilon(0.01));
}

TEST_CASE("Slope estimator: a nose that dives under the brakes is no descent", "[slope]")
{
  constexpr double braking{ -3.0 };
  const auto ground = attitude(0.7, 0.05);
  const auto state = driving(ground, ground * attitude(0.0, 0.01 * braking), 0.0);
  estimation::SlopeEstimator estimator{ params() };

  settle(estimator, state, accelerating(braking));

  CHECK(estimator.slope(state).along(0.7) == Approx(std::tan(0.05)).margin(0.001));
}

TEST_CASE("Slope estimator: a body that leans out of a bend is no side slope", "[slope]")
{
  constexpr double lateral{ 3.0 };
  const auto ground = attitude(0.7, 0.0, 0.04);
  const auto state = driving(ground, ground * attitude(0.0, 0.0, 0.02 * lateral), 0.0);
  estimation::SlopeEstimator estimator{ params() };

  settle(estimator, state, accelerating(0.0, lateral));

  CHECK(estimator.slope(state).across(0.7) == Approx(std::tan(0.04)).margin(0.001));
}

TEST_CASE("Slope estimator: the slope is less certain while the suspension deflects", "[slope]")
{
  const auto level = attitude(0.0, 0.0);
  const auto state = driving(level, level, 0.0);
  estimation::SlopeEstimator steady{ params() };
  estimation::SlopeEstimator braking{ params() };

  settle(steady, state, accelerating(0.0));
  settle(braking, state, accelerating(-4.0));

  CHECK(braking.slope(state).deviation_along(0.0) > 2.0 * steady.slope(state).deviation_along(0.0));
}

TEST_CASE("Slope estimator: the movement corrects a deflection that the suspension model misses", "[slope]")
{
  // The nose dives by half more than the model says.
  constexpr double braking{ -4.0 };
  const auto level = attitude(0.7, 0.0);
  const Eigen::Matrix3d body = level * attitude(0.0, 1.5 * 0.01 * braking);
  estimation::SlopeEstimator estimator{ params() };
  settle(estimator, driving(level, body, 8.0), accelerating(braking));

  const auto crawling = estimator.slope(driving(level, body, 0.1));
  const auto fast = estimator.slope(driving(level, body, 8.0));

  CHECK(crawling.along(0.7) == Approx(-0.02).margin(0.001));
  CHECK(std::abs(fast.along(0.7)) < 0.006);
  CHECK(fast.deviation_along(0.7) < 0.6 * crawling.deviation_along(0.7));
}

TEST_CASE("Slope estimator: the movement along the heading shows nothing of the side slope", "[slope]")
{
  const auto level = attitude(0.7, 0.0);
  estimation::SlopeEstimator estimator{ params() };
  settle(estimator, driving(level, level, 8.0), accelerating(0.0, 3.0));

  const auto crawling = estimator.slope(driving(level, level, 0.1));
  const auto fast = estimator.slope(driving(level, level, 8.0));

  CHECK(fast.across(0.7) == Approx(crawling.across(0.7)).margin(1e-4));
  CHECK(fast.deviation_across(0.7) == Approx(crawling.deviation_across(0.7)).epsilon(0.01));
}

TEST_CASE("Slope estimator: the turn of the body over a crest gives the trend of the slope", "[slope][trend]")
{
  // The nose sinks by 0.08 rad/s at 4 m/s: 0.02 per meter.
  const auto body = attitude(0.7, 0.05);
  auto state = driving(body, body, 4.0);
  state.angular_rate = { 0.0, 0.08, 0.0 };
  estimation::SlopeEstimator estimator{ params() };

  settle(estimator, state, accelerating(0.0));

  const auto trend = estimator.trend(state);
  REQUIRE(trend);
  CHECK(trend->change_per_meter == Approx(-0.02).epsilon(0.02));
  CHECK(trend->standard_deviation < 0.005);
}

TEST_CASE("Slope estimator: the trend is along the heading, also when the vehicle backs up", "[slope][trend][reverse]")
{
  // The nose sinks by 0.08 rad/s at 4 m/s backward, so the slope ahead of the nose is steeper by 0.02 per meter.
  const auto body = attitude(0.7, 0.05);
  auto state = driving(body, body, -4.0);
  state.angular_rate = { 0.0, 0.08, 0.0 };
  estimation::SlopeEstimator estimator{ params() };

  settle(estimator, state, accelerating(0.0));

  REQUIRE(estimator.trend(state));
  CHECK(estimator.trend(state)->change_per_meter == Approx(0.02).epsilon(0.02));
}

TEST_CASE("Slope estimator: a turn on a constant side slope gives no trend", "[slope][trend]")
{
  const auto body = attitude(0.7, 0.0, 0.1);
  auto state = driving(body, body, 4.0);
  state.angular_rate = { 0.0, 0.0, 0.5 };
  estimation::SlopeEstimator estimator{ params() };

  settle(estimator, state, accelerating(0.0));

  REQUIRE(estimator.trend(state));
  CHECK(estimator.trend(state)->change_per_meter == Approx(0.0).margin(1e-6));
}

TEST_CASE("Slope estimator: a nose that starts to dive under the brakes gives no trend larger than its deviation",
  "[slope][trend]")
{
  constexpr double braking{ -3.0 };
  constexpr double dive_time{ 0.1 };// [s]
  const auto level = attitude(0.0, 0.0);
  auto state = driving(level, level, 4.0);
  estimation::SlopeEstimator estimator{ params() };
  settle(estimator, state, accelerating(0.0));

  state.angular_rate = { 0.0, -0.01 * braking / dive_time, 0.0 };
  settle(estimator, state, accelerating(braking), static_cast<int>(dive_time / imu_period));

  const auto trend = estimator.trend(state);
  REQUIRE(trend);
  CHECK(std::abs(trend->change_per_meter) < trend->standard_deviation);
}

TEST_CASE("Slope estimator: a vehicle that hardly moves shows no trend", "[slope][trend]")
{
  const auto level = attitude(0.0, 0.0);
  const auto state = driving(level, level, 0.1);
  estimation::SlopeEstimator estimator{ params() };

  settle(estimator, state, accelerating(0.0));

  CHECK_FALSE(estimator.trend(state));
}
