#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <optional>

#include "control/estimate_switch.hpp"

using Catch::Approx;
using control::EstimateStatus;
using control::EstimateSwitch;
using control::StateEstimate;

namespace {
constexpr double period{ 0.02 };// [s] of the control cycles
constexpr double speed{ 5.0 };// [m/s]

// The vehicle drives east from the origin at 5 m/s. The filter sees it exactly.
auto filter_at(double time) -> StateEstimate
{
  return control::exact_estimate({ .x = speed * time, .y = 0.0, .yaw = 0.0, .speed = speed }, time);
}

// The backup sees it 0.4 m to the north, turned by 0.05 rad.
auto backup_at(double time) -> StateEstimate
{
  return control::exact_estimate({ .x = speed * time, .y = 0.4, .yaw = 0.05, .speed = speed }, time);
}

auto with_status(StateEstimate estimate, EstimateStatus position) -> StateEstimate
{
  estimate.status.position = position;
  return estimate;
}

// Runs the switch on both producers until `end`, and gives the last estimate.
auto run_both(EstimateSwitch& estimates, double end) -> StateEstimate
{
  std::optional<StateEstimate> last;
  for (double time = 0.0; time < end; time += period) { last = estimates.choose(filter_at(time), backup_at(time), time); }
  return *last;
}

// The filter gives its estimate of `failed_at` from then on. Gives the last estimate of the switch.
auto run_with_dead_filter(EstimateSwitch& estimates, double failed_at, double end) -> StateEstimate
{
  std::optional<StateEstimate> last;
  for (double time = failed_at; time < end; time += period) {
    last = estimates.choose(filter_at(failed_at), backup_at(time), time);
  }
  return *last;
}

auto position_in_odom(const StateEstimate& estimate) -> Eigen::Vector2d
{
  return estimate.odom_to_map.inverse().apply({ estimate.state.x, estimate.state.y });
}
}// namespace

TEST_CASE("The estimate is that of the filter while it works", "[estimate_switch]")
{
  EstimateSwitch estimates;

  const auto estimate = run_both(estimates, 1.0);

  CHECK_FALSE(estimates.uses_backup());
  CHECK(estimate.state.y == 0.0);
  CHECK(estimate.odom_to_map == control::FrameTransform{});
}

TEST_CASE("When the filter falls silent, the backup takes over before the runtime stops the vehicle", "[estimate_switch]")
{
  EstimateSwitch estimates;
  (void)run_both(estimates, 1.0);

  const auto estimate = run_with_dead_filter(estimates, 1.0, 1.15);

  CHECK(estimates.uses_backup());
  CHECK(estimate.from_backup);
  CHECK(estimate.state.y == Approx(0.4));
}

TEST_CASE("At the switch, the pose in odom goes on and odom moves in map", "[estimate_switch][odom]")
{
  EstimateSwitch estimates;
  (void)run_both(estimates, 1.0);

  const auto estimate = run_with_dead_filter(estimates, 1.0, 1.15);

  const auto place = position_in_odom(estimate);
  CHECK(place.x() == Approx(speed * estimate.valid_at).margin(1e-3));
  CHECK(place.y() == Approx(0.0).margin(0.02));
  CHECK(estimate.odom_to_map.rotation == Approx(0.05));
}

TEST_CASE("A step of the backup after the switch moves odom in map and not the pose in odom", "[estimate_switch][odom]")
{
  EstimateSwitch estimates;
  (void)run_both(estimates, 1.0);
  const auto before = run_with_dead_filter(estimates, 1.0, 1.15);
  auto stepped = backup_at(before.valid_at);
  stepped.state.y += 1.0;
  stepped.odom_to_map.translation = { 0.0, 1.0 };

  const auto after = estimates.choose(filter_at(1.0), stepped, 1.15);

  REQUIRE(after.has_value());
  CHECK((position_in_odom(*after) - position_in_odom(before)).norm() < 1e-9);
}

TEST_CASE("When the filter gives no usable position, the backup takes over at once", "[estimate_switch]")
{
  EstimateSwitch estimates;
  (void)run_both(estimates, 1.0);

  (void)estimates.choose(with_status(filter_at(1.0), EstimateStatus::invalid), backup_at(1.0), 1.0);

  CHECK(estimates.uses_backup());
}

TEST_CASE("A filter that carries the position on through a GNSS outage stays in use", "[estimate_switch]")
{
  EstimateSwitch estimates;
  (void)run_both(estimates, 1.0);

  (void)estimates.choose(with_status(filter_at(1.0), EstimateStatus::dead_reckoning), backup_at(1.0), 1.0);

  CHECK_FALSE(estimates.uses_backup());
}

TEST_CASE("A backup without fixes does not take over", "[estimate_switch]")
{
  EstimateSwitch estimates;
  (void)run_both(estimates, 1.0);

  const auto estimate = estimates.choose(with_status(filter_at(1.0), EstimateStatus::invalid),
    with_status(backup_at(1.0), EstimateStatus::dead_reckoning),
    1.0);

  CHECK_FALSE(estimates.uses_backup());
  CHECK(estimate->status.position == EstimateStatus::invalid);
}

TEST_CASE("A backup that is silent too does not take over", "[estimate_switch]")
{
  EstimateSwitch estimates;
  (void)run_both(estimates, 1.0);

  for (double time = 1.0; time < 2.0; time += period) { (void)estimates.choose(filter_at(1.0), backup_at(1.0), time); }

  CHECK_FALSE(estimates.uses_backup());
}

TEST_CASE("A backup that falls silent together with the filter does not take over, also when it arrives later",
  "[estimate_switch]")
{
  EstimateSwitch estimates;
  constexpr double latency{ 0.04 };
  for (double time = latency; time < 1.0; time += period) {
    (void)estimates.choose(filter_at(time), backup_at(time - latency), time);
  }

  for (double time = 1.0; time < 2.0; time += period) {
    (void)estimates.choose(filter_at(1.0), backup_at(std::min(time - latency, 1.0)), time);
  }

  CHECK_FALSE(estimates.uses_backup());
}

TEST_CASE("Before the filter starts, the backup does not take over", "[estimate_switch]")
{
  EstimateSwitch estimates;

  const auto estimate = estimates.choose(std::nullopt, backup_at(0.0), 0.0);

  CHECK_FALSE(estimates.uses_backup());
  CHECK_FALSE(estimate.has_value());
}

TEST_CASE("The backup stays in use while the vehicle drives, also when the filter works again", "[estimate_switch]")
{
  EstimateSwitch estimates;
  (void)run_both(estimates, 1.0);
  (void)run_with_dead_filter(estimates, 1.0, 1.2);

  for (double time = 1.2; time < 3.0; time += period) {
    (void)estimates.choose(filter_at(time), backup_at(time), time);
  }

  CHECK(estimates.uses_backup());
}

TEST_CASE("When the vehicle stands, the filter takes over again and the pose in odom goes on", "[estimate_switch][odom]")
{
  EstimateSwitch estimates;
  (void)run_both(estimates, 1.0);
  (void)run_with_dead_filter(estimates, 1.0, 1.2);
  auto filter = filter_at(1.2);
  auto backup = backup_at(1.2);
  filter.state.speed = 0.0;
  backup.state.speed = 0.0;
  const auto before = estimates.choose(filter_at(1.0), backup, 1.2);
  REQUIRE(estimates.uses_backup());

  backup.valid_at = filter.valid_at = 1.22;
  const auto after = estimates.choose(filter, backup, 1.22);

  CHECK_FALSE(estimates.uses_backup());
  CHECK(after->state.y == 0.0);
  CHECK((position_in_odom(*after) - position_in_odom(*before)).norm() < 1e-9);
}
