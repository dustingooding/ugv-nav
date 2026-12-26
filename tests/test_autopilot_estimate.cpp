#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <optional>

#include "mavlink_link/autopilot_clock.hpp"
#include "mavlink_link/autopilot_estimate.hpp"

using Catch::Approx;
using control::EstimateStatus;
using mavlink_link::AutopilotClock;
using mavlink_link::AutopilotEstimateAdapter;
using mavlink_link::CompanionMeasurement;

namespace {
constexpr double clock_offset{ 18.0 };

auto synchronized_clock(double round_trip = 0.0) -> AutopilotClock
{
  AutopilotClock clock;
  const auto request = clock.request(1.0);
  const double answered = 1.0 + round_trip / 2.0 + clock_offset;
  clock.receive({ .answered_ns = std::llround(answered * 1e9), .asked_ns = request.asked_ns }, 1.0 + round_trip);
  return clock;
}

// The autopilot at `time` [s] on the local clock, on its way east at 2 m/s with a fixed RTK solution of 2 cm.
auto healthy_at(double time) -> CompanionMeasurement
{
  CompanionMeasurement measurement;
  const double stamp = time + clock_offset;
  measurement.state = control::VehicleState{ .x = 2.0 * time, .y = 0.0, .yaw = 0.0, .speed = 2.0 };
  measurement.velocity = { 2.0, 0.0 };
  measurement.measured_at = stamp;
  measurement.filter = { .time = stamp,
    .sample = { .attitude_good = true, .velocity_good = true, .position_good = true } };
  measurement.gnss = { .time = stamp,
    .sample = { .fix = GPS_FIX_TYPE_RTK_FIXED, .position_deviation = 0.02, .speed_deviation = 0.05 } };
  return measurement;
}

// The same without a fix since `last_fix`.
auto without_fix_since(double last_fix, double time) -> CompanionMeasurement
{
  auto measurement = healthy_at(time);
  measurement.gnss->time = last_fix + clock_offset;
  measurement.gnss->sample.fix = GPS_FIX_TYPE_NO_FIX;
  return measurement;
}
}// namespace

TEST_CASE("The autopilot estimate states the accuracy of the receiver and the local time of the solution")
{
  AutopilotEstimateAdapter adapter;
  const auto estimate = adapter.update(healthy_at(5.0), synchronized_clock());

  REQUIRE(estimate.has_value());
  CHECK(estimate->valid_at == Approx(5.0).margin(1e-6));
  CHECK(estimate->position_source == control::PositionSource::external_filter);
  CHECK(estimate->status.position == EstimateStatus::aligned);
  CHECK(estimate->status.heading == EstimateStatus::aligned);
  CHECK(estimate->status.speed == EstimateStatus::aligned);
  CHECK(estimate->position_standard_deviation() == Approx(0.02).margin(1e-4));
  CHECK(std::sqrt(estimate->speed_variance) == Approx(0.05).margin(1e-6));
  CHECK(std::sqrt(estimate->pose_covariance(2, 2)) == Approx(adapter.settings().heading_deviation));
}

TEST_CASE("There is no autopilot estimate before the clocks agree")
{
  AutopilotEstimateAdapter adapter;
  CHECK_FALSE(adapter.update(healthy_at(5.0), AutopilotClock{}).has_value());
}

TEST_CASE("The autopilot estimate is unusable before the autopilot states the health of its filter")
{
  AutopilotEstimateAdapter adapter;
  auto measurement = healthy_at(5.0);
  measurement.filter.reset();
  const auto estimate = adapter.update(measurement, synchronized_clock());

  REQUIRE(estimate.has_value());
  CHECK(estimate->status.position == EstimateStatus::invalid);
  CHECK(estimate->status.heading == EstimateStatus::invalid);
  CHECK(estimate->status.speed == EstimateStatus::invalid);
}

TEST_CASE("An old report on the health of the filter does not count")
{
  AutopilotEstimateAdapter adapter;
  auto measurement = healthy_at(5.0);
  measurement.filter->time -= adapter.settings().status_timeout + 0.1;
  const auto estimate = adapter.update(measurement, synchronized_clock());

  CHECK(estimate->status.position == EstimateStatus::invalid);
}

TEST_CASE("An innovation test ratio is a share of the gate, not a variance: a high one widens the deviation")
{
  AutopilotEstimateAdapter adapter;
  auto measurement = healthy_at(5.0);
  measurement.filter->sample.position_ratio = 0.6;
  measurement.filter->sample.velocity_ratio = 0.1;
  measurement.filter->sample.compass_ratio = 0.5;
  const auto estimate = adapter.update(measurement, synchronized_clock());

  CHECK(estimate->status.position == EstimateStatus::aligned);
  CHECK(estimate->position_standard_deviation() == Approx(0.6 * 5.0 * 0.02).margin(1e-4));
  CHECK(std::sqrt(estimate->speed_variance) == Approx(0.05).margin(1e-6));
  CHECK(
    std::sqrt(estimate->pose_covariance(2, 2)) == Approx(0.5 * 3.0 * adapter.settings().heading_deviation).margin(1e-6));
}

TEST_CASE("Without a fix, the autopilot estimate is dead reckoning and its deviation grows, while the autopilot still "
          "calls its position good")
{
  AutopilotEstimateAdapter adapter;
  const auto clock = synchronized_clock();
  adapter.update(healthy_at(5.0), clock);
  const auto early = adapter.update(without_fix_since(5.0, 5.5), clock);
  const auto later = adapter.update(without_fix_since(5.0, 8.0), clock);
  const auto last = adapter.update(without_fix_since(5.0, 11.0), clock);

  CHECK(early->status.position == EstimateStatus::aligned);
  CHECK(later->status.position == EstimateStatus::dead_reckoning);
  CHECK(later->status.speed == EstimateStatus::dead_reckoning);
  CHECK(later->position_standard_deviation() > 0.5);
  CHECK(last->position_standard_deviation() > later->position_standard_deviation());
  CHECK(last->speed_variance > later->speed_variance);
}

TEST_CASE("Fixes that the autopilot rejects do not correct its position")
{
  AutopilotEstimateAdapter adapter;
  const auto clock = synchronized_clock();
  adapter.update(healthy_at(5.0), clock);
  auto measurement = healthy_at(8.0);
  measurement.filter->sample.position_ratio = 1.2;
  const auto estimate = adapter.update(measurement, clock);

  CHECK(estimate->status.position == EstimateStatus::dead_reckoning);
  CHECK(estimate->position_standard_deviation() > 0.5);
}

TEST_CASE("The autopilot estimate loses each quantity that the autopilot no longer calls good")
{
  AutopilotEstimateAdapter adapter;
  const auto clock = synchronized_clock();
  adapter.update(healthy_at(4.9), clock);
  auto measurement = healthy_at(5.0);
  measurement.filter->sample.position_good = false;
  auto estimate = adapter.update(measurement, clock);
  CHECK(estimate->status.position == EstimateStatus::invalid);
  CHECK(estimate->status.speed == EstimateStatus::aligned);

  measurement = healthy_at(5.1);
  measurement.filter->sample.constant_position = true;
  estimate = adapter.update(measurement, clock);
  CHECK(estimate->status.position == EstimateStatus::invalid);
  CHECK(estimate->status.speed == EstimateStatus::invalid);

  measurement = healthy_at(5.2);
  measurement.filter->sample.attitude_good = false;
  estimate = adapter.update(measurement, clock);
  CHECK(estimate->status.heading == EstimateStatus::invalid);
}

TEST_CASE("The heading of the autopilot is usable before its first fix")
{
  AutopilotEstimateAdapter adapter;
  auto measurement = without_fix_since(5.0, 5.0);
  measurement.filter->sample.position_good = false;
  measurement.filter->sample.velocity_good = false;
  const auto estimate = adapter.update(measurement, synchronized_clock());

  CHECK(estimate->status.heading == EstimateStatus::aligned);
  CHECK(estimate->status.position == EstimateStatus::invalid);
  CHECK(estimate->status.speed == EstimateStatus::invalid);
}

TEST_CASE("A receiver that states no accuracy gets the declared one of its kind of fix, never zero")
{
  AutopilotEstimateAdapter adapter;
  const auto clock = synchronized_clock();
  auto measurement = healthy_at(5.0);
  measurement.gnss->sample.position_deviation.reset();
  measurement.gnss->sample.speed_deviation.reset();
  const double fixed = adapter.update(measurement, clock)->position_standard_deviation();
  measurement.measured_at += 0.1;
  measurement.gnss->sample.fix = GPS_FIX_TYPE_3D_FIX;
  const auto code_only = adapter.update(measurement, clock);

  CHECK(fixed > 0.0);
  CHECK(code_only->position_standard_deviation() > 10.0 * fixed);
  CHECK(code_only->speed_variance > 0.0);
}

TEST_CASE("A jump of the autopilot's position is a step of the estimate, and driving is none")
{
  AutopilotEstimateAdapter adapter;
  const auto clock = synchronized_clock();
  for (double time = 5.0; time < 6.0; time += 0.04) { adapter.update(healthy_at(time), clock); }
  const auto before = adapter.update(healthy_at(6.0), clock);
  CHECK(before->odom_to_map.translation.isZero(0.0));
  CHECK(before->position_resets == 0);

  auto moved = healthy_at(6.04);
  moved.state->y += 1.0;
  const auto after = adapter.update(moved, clock);
  CHECK(after->odom_to_map.translation.x() == Approx(0.0).margin(1e-6));
  CHECK(after->odom_to_map.translation.y() == Approx(1.0).margin(1e-6));
  CHECK(after->position_resets == 1);
  // The same solution again is no other step.
  CHECK(adapter.update(moved, clock)->position_resets == 1);
}

TEST_CASE("The doubt about the clock of the autopilot widens the position along the heading")
{
  AutopilotEstimateAdapter adapter;
  const auto estimate = adapter.update(healthy_at(1.1), synchronized_clock(0.1));

  CHECK(std::sqrt(estimate->pose_covariance(0, 0)) == Approx(std::hypot(0.02, 2.0 * 0.05)).margin(1e-3));
  CHECK(std::sqrt(estimate->pose_covariance(1, 1)) == Approx(0.02).margin(1e-6));
}
