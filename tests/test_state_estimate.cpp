#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>
#include <numbers>

#include "control/state_estimate.hpp"

TEST_CASE("State estimate: an exact estimate has the state, the time and no uncertainty", "[state_estimate]")
{
  const control::VehicleState state{ .x = 3.0, .y = -1.0, .yaw = 0.4, .speed = 2.0 };

  const auto estimate = control::exact_estimate(state, 7.5);

  CHECK(estimate.valid_at == 7.5);
  CHECK(estimate.state.x == 3.0);
  CHECK(estimate.state.y == -1.0);
  CHECK(estimate.state.yaw == 0.4);
  CHECK(estimate.state.speed == 2.0);
  CHECK(estimate.pose_covariance.isZero());
  CHECK(estimate.speed_variance == 0.0);
  CHECK(estimate.position_standard_deviation() == 0.0);
}

TEST_CASE("State estimate: an exact estimate is aligned and has no ground slope", "[state_estimate]")
{
  const auto estimate = control::exact_estimate({}, 0.0);

  CHECK(estimate.status.position == control::EstimateStatus::aligned);
  CHECK(estimate.status.heading == control::EstimateStatus::aligned);
  CHECK(estimate.status.speed == control::EstimateStatus::aligned);
  CHECK(estimate.position_source == control::PositionSource::ground_truth);
  CHECK_FALSE(estimate.slope.has_value());
  CHECK_FALSE(estimate.slope_trend.has_value());
}

TEST_CASE("State estimate: the position standard deviation is the one of the least certain direction",
  "[state_estimate]")
{
  control::StateEstimate estimate;
  estimate.pose_covariance(0, 0) = 0.04;
  estimate.pose_covariance(1, 1) = 0.01;

  CHECK(estimate.position_standard_deviation() == Catch::Approx(0.2));
}

TEST_CASE("State estimate: a correlated position error is largest along the diagonal", "[state_estimate]")
{
  control::StateEstimate estimate;
  estimate.pose_covariance(0, 0) = 0.05;
  estimate.pose_covariance(1, 1) = 0.05;
  estimate.pose_covariance(0, 1) = 0.04;
  estimate.pose_covariance(1, 0) = 0.04;

  CHECK(estimate.position_standard_deviation() == Catch::Approx(0.3));
}

TEST_CASE("State estimate: the slope along and across the heading come from the gradient in the map frame",
  "[state_estimate]")
{
  const control::GroundSlope slope{ .east = 0.06, .north = -0.02 };
  const double yaw = std::numbers::pi / 2.0;

  CHECK(slope.along(yaw) == Catch::Approx(-0.02));
  CHECK(slope.across(yaw) == Catch::Approx(-0.06));
}

TEST_CASE("State estimate: the deviations of the slope along and across the heading come from its covariance",
  "[state_estimate]")
{
  control::GroundSlope slope;
  slope.covariance.diagonal() << 0.01 * 0.01, 0.03 * 0.03;
  const double yaw = std::numbers::pi / 2.0;

  CHECK(slope.deviation_along(yaw) == Catch::Approx(0.03));
  CHECK(slope.deviation_across(yaw) == Catch::Approx(0.01));
}

TEST_CASE("State estimate: an IMU reading at rest on a plane gives the gradient of the plane", "[state_estimate]")
{
  // A plane z = 0.1·east − 0.05·north, and a vehicle on it heading 30° north of east. The gravity terms are the
  // components of gravity along the forward, left and up axes of a body that lies in the plane.
  const double east_rise = 0.1;
  const double north_rise = -0.05;
  const double yaw = std::numbers::pi / 6.0;
  const Eigen::Vector3d up = Eigen::Vector3d{ -east_rise, -north_rise, 1.0 }.normalized();
  const Eigen::Vector3d heading{ std::cos(yaw), std::sin(yaw), 0.0 };
  const Eigen::Vector3d forward = (heading - heading.dot(up) * up).normalized();
  const Eigen::Vector3d left = up.cross(forward);
  const Eigen::Vector3d gravity{ 0.0, 0.0, -control::standard_gravity };
  const control::ImuReading reading{ .longitudinal_gravity = gravity.dot(forward),
    .lateral_gravity = gravity.dot(left),
    .normal_gravity = -gravity.dot(up) };

  const auto slope = control::slope_from_gravity(reading, yaw);

  CHECK(slope.east == Catch::Approx(east_rise).margin(1e-9));
  CHECK(slope.north == Catch::Approx(north_rise).margin(1e-9));
}

TEST_CASE("State estimate: level gravity gives a level slope", "[state_estimate]")
{
  const auto slope = control::slope_from_gravity(control::ImuReading{}, 1.0);

  CHECK(slope.east == Catch::Approx(0.0).margin(1e-12));
  CHECK(slope.north == Catch::Approx(0.0).margin(1e-12));
}
