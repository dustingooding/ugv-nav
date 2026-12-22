#include <cmath>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/tilt_filter.hpp"
#include "control/vehicle_state.hpp"

using Catch::Approx;
using control::standard_gravity;

namespace {
constexpr double dt = 0.01;
constexpr double time_constant = 3.0;

// The specific force of a unit at rest or in steady motion `acceleration` (in its axes) under `gravity`.
auto specific_force(const Eigen::Vector3d& acceleration, const Eigen::Vector3d& gravity) -> Eigen::Vector3d
{
  return acceleration - gravity;
}

auto pitched_gravity(double pitch) -> Eigen::Vector3d
{
  return { standard_gravity * std::sin(pitch), 0.0, -standard_gravity * std::cos(pitch) };
}
}// namespace

TEST_CASE("A tilt filter has no gravity before its first sample", "[tilt]")
{
  const control::TiltFilter filter{ time_constant };

  CHECK_FALSE(filter.gravity().has_value());
}

TEST_CASE("A tilt filter starts from the gravity that a unit at rest reads", "[tilt]")
{
  control::TiltFilter filter{ time_constant };
  const auto gravity = pitched_gravity(0.1);

  filter.update(specific_force(Eigen::Vector3d::Zero(), gravity), Eigen::Vector3d::Zero(), std::nullopt, dt);

  REQUIRE(filter.gravity().has_value());
  CHECK(filter.gravity()->x() == Approx(gravity.x()));
  CHECK(filter.gravity()->z() == Approx(gravity.z()));
}

TEST_CASE("A tilt filter turns gravity with the gyro", "[tilt]")
{
  control::TiltFilter filter{ time_constant };
  const Eigen::Vector3d level = pitched_gravity(0.0);
  filter.update(specific_force(Eigen::Vector3d::Zero(), level), Eigen::Vector3d::Zero(), std::nullopt, dt);

  // The nose goes down by 0.1 rad in one second.
  const Eigen::Vector3d pitch_rate{ 0.0, 0.1, 0.0 };
  for (int step = 0; step < 100; ++step) {
    filter.update(Eigen::Vector3d::Zero(), pitch_rate, std::nullopt, dt);
  }

  const auto expected = pitched_gravity(0.1);
  CHECK(filter.gravity()->x() == Approx(expected.x()).epsilon(0.01));
  CHECK(filter.gravity()->z() == Approx(expected.z()).epsilon(0.01));
}

TEST_CASE("A tilt filter does not read an acceleration from another source as a tilt", "[tilt]")
{
  control::TiltFilter filter{ time_constant };
  const Eigen::Vector3d level = pitched_gravity(0.0);
  filter.update(specific_force(Eigen::Vector3d::Zero(), level), Eigen::Vector3d::Zero(), std::nullopt, dt);

  const Eigen::Vector3d acceleration{ 2.0, 1.0, 0.0 };
  for (int step = 0; step < 1000; ++step) {
    filter.update(specific_force(acceleration, level),
      Eigen::Vector3d::Zero(),
      control::PlanarMotion{ .longitudinal_acceleration = 2.0, .lateral_acceleration = 1.0 },
      dt);
  }

  CHECK(filter.gravity()->x() == Approx(0.0).margin(1e-9));
  CHECK(filter.gravity()->y() == Approx(0.0).margin(1e-9));
}

TEST_CASE("A tilt filter holds a gyro bias to a small tilt with the accelerometer", "[tilt]")
{
  const Eigen::Vector3d level = pitched_gravity(0.0);
  const Eigen::Vector3d bias{ 0.0, 0.01, 0.0 };
  const auto tilt_after_drift = [&](std::optional<control::PlanarMotion> motion) {
    control::TiltFilter filter{ time_constant };
    filter.update(specific_force(Eigen::Vector3d::Zero(), level), Eigen::Vector3d::Zero(), std::nullopt, dt);
    for (int step = 0; step < 3000; ++step) {
      filter.update(specific_force(Eigen::Vector3d::Zero(), level), bias, motion, dt);
    }
    return std::atan2(filter.gravity()->x(), -filter.gravity()->z());
  };

  // The bias times the time constant.
  CHECK(tilt_after_drift(control::PlanarMotion{}) == Approx(0.03).epsilon(0.05));
  CHECK(tilt_after_drift(std::nullopt) == Approx(0.3).epsilon(0.05));
}

TEST_CASE("A tilt filter keeps the size of gravity", "[tilt]")
{
  control::TiltFilter filter{ time_constant };
  filter.update(Eigen::Vector3d{ 0.5, 0.0, 9.0 }, Eigen::Vector3d::Zero(), std::nullopt, dt);

  CHECK(filter.gravity()->norm() == Approx(standard_gravity));
}

TEST_CASE("A tilt filter forgets its gravity on reset", "[tilt]")
{
  control::TiltFilter filter{ time_constant };
  filter.update(Eigen::Vector3d{ 0.0, 0.0, standard_gravity }, Eigen::Vector3d::Zero(), std::nullopt, dt);

  filter.reset();

  CHECK_FALSE(filter.gravity().has_value());
}
