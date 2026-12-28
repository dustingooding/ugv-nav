#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "control/path_shift.hpp"

using Catch::Approx;
using control::PathShift;
using control::ShiftGround;
using control::ShiftLattice;

namespace {
constexpr double dry_cost = 7.0;
constexpr double stream_cost = 60.0;
constexpr double window = 40.0;// [m]

auto lattice() -> ShiftLattice { return ShiftLattice::within(0.03, 0.25, 0.1); }

auto no_shift() -> PathShift { return { .lattice = lattice() }; }

// A stream along the path from `begin` to `end` [m], that a vehicle clears when it is 1.5 m beside the path. The vehicle may go
// 5 m to each side.
auto stream_between(double begin, double end) -> ShiftGround
{
  return { .cost = [=](double distance, double offset) -> std::optional<double> {
            const bool in_stream = distance >= begin and distance <= end and std::abs(offset) < 1.5;
            return in_stream ? stream_cost : dry_cost;
          },
    .most_offset = [](double) { return 5.0; } };
}

auto chosen(const ShiftGround& ground, const PathShift& present = no_shift(), double start = 0.0) -> PathShift
{
  return control::choose_shift(present, ground, {}, start, start + window).value();
}
}// namespace

TEST_CASE("Path shift: the lattice bends no more than its curvature and is no steeper than allowed", "[path_shift]")
{
  const auto fine = ShiftLattice::within(0.03, 0.25, 0.1);

  CHECK(fine.curvature() == Approx(0.03));
  CHECK(fine.most_slope * fine.slope_step() <= 0.25);
  CHECK((fine.most_slope + 1) * fine.slope_step() > 0.25);
}

TEST_CASE("Path shift: on even ground the vehicle stays on its path", "[path_shift]")
{
  CHECK(chosen(stream_between(1000.0, 1001.0)).is_none());
}

TEST_CASE("Path shift: the vehicle goes beside a stream that runs along its path", "[path_shift]")
{
  const auto shift = chosen(stream_between(20.0, 80.0));

  CHECK(shift.at(0.0).offset == 0.0);
  for (double distance = 21.0; distance <= 38.0; distance += 1.0) {
    CAPTURE(distance);
    CHECK(std::abs(shift.at(distance).offset) >= 1.4);
    CHECK(std::abs(shift.at(distance).offset) <= 2.1);
  }
}

TEST_CASE("Path shift: the shift is smooth", "[path_shift]")
{
  const auto shift = chosen(stream_between(20.0, 80.0));

  constexpr double step = 0.01;
  for (double distance = 0.0; distance < window; distance += step) {
    const auto here = shift.at(distance);
    const auto next = shift.at(distance + step);
    CAPTURE(distance);
    REQUIRE(next.offset - here.offset == Approx(here.slope * step).margin(1e-5));
    REQUIRE(std::abs(next.slope - here.slope) <= 0.03 * step + 1e-9);
    REQUIRE(std::abs(here.curvature) <= 0.03 + 1e-9);
  }
}

TEST_CASE("Path shift: a small gain does not take the vehicle off its path", "[path_shift]")
{
  // The stream costs 53 more on each meter, so 2 m of it give less than the least gain of 200.
  CHECK(chosen(stream_between(20.0, 22.0)).is_none());
}

TEST_CASE("Path shift: the vehicle comes back to its path after the stream", "[path_shift]")
{
  const auto ground = stream_between(20.0, 50.0);
  auto shift = no_shift();
  for (double start = 0.0; start < 100.0; start += 1.0) { shift = chosen(ground, shift, start); }

  CHECK(shift.at(100.0).offset == Approx(0.0).margin(0.11));
}

TEST_CASE("Path shift: a new choice goes on from the present shift without a step", "[path_shift]")
{
  const auto ground = stream_between(20.0, 50.0);
  auto shift = no_shift();
  for (double start = 0.0; start < 100.0; start += 0.7) {
    const auto next = chosen(ground, shift, start);
    CAPTURE(start);
    REQUIRE(next.at(start).offset == Approx(shift.at(start).offset).margin(1e-9));
    REQUIRE(next.at(start).slope == Approx(shift.at(start).slope).margin(1e-9));
    shift = next;
  }
}

TEST_CASE("Path shift: the vehicle does not change sides for a side that is a little cheaper", "[path_shift]")
{
  const auto even = stream_between(20.0, 80.0);
  auto shift = chosen(even);
  const bool left = shift.at(35.0).offset > 0.0;
  auto uneven = even;
  uneven.cost = [=](double distance, double offset) -> std::optional<double> {
    const bool on_other_side = left ? offset < -1.0 : offset > 1.0;
    return even.cost(distance, offset).value() - (on_other_side ? 2.0 : 0.0);
  };

  for (double start = 1.0; start < 40.0; start += 1.0) {
    shift = chosen(uneven, shift, start);
    CAPTURE(start);
    CHECK((shift.at(start + 20.0).offset > 0.0) == left);
  }
}

TEST_CASE("Path shift: the vehicle stays within the limit at a waypoint in the stream", "[path_shift]")
{
  constexpr double waypoint = 30.0;
  constexpr double tolerance = 0.5;
  auto ground = stream_between(10.0, 60.0);
  ground.most_offset = [](double distance) { return std::abs(distance - waypoint) < 1.0 ? tolerance : 5.0; };

  const auto shift = chosen(ground);

  CHECK(std::abs(shift.at(waypoint).offset) <= tolerance);
}

TEST_CASE("Path shift: the vehicle goes to the side that it may go to", "[path_shift]")
{
  auto ground = stream_between(20.0, 80.0);
  const auto open_cost = ground.cost;
  ground.cost = [=](double distance, double offset) -> std::optional<double> {
    if (offset > 1.0) { return std::nullopt; }
    return open_cost(distance, offset);
  };

  CHECK(chosen(ground).at(35.0).offset <= -1.4);
}

TEST_CASE("Path shift: with no way beside the stream, the vehicle stays on its path", "[path_shift]")
{
  auto ground = stream_between(20.0, 80.0);
  const auto open_cost = ground.cost;
  ground.cost = [=](double distance, double offset) -> std::optional<double> {
    if (std::abs(offset) > 1.0) { return std::nullopt; }
    return open_cost(distance, offset);
  };

  CHECK(chosen(ground).is_none());
}

TEST_CASE("Path shift: when the present shift leads onto ground that is closed, the vehicle takes another one",
  "[path_shift]")
{
  const auto open = stream_between(20.0, 80.0);
  const auto shift = chosen(open);
  const bool left = shift.at(35.0).offset > 0.0;
  auto closed = open;
  closed.cost = [=](double distance, double offset) -> std::optional<double> {
    const bool on_shift = left ? offset > 1.0 : offset < -1.0;
    if (distance > 30.0 and on_shift) { return std::nullopt; }
    return open.cost(distance, offset);
  };

  const auto next = chosen(closed, shift, 5.0);

  CHECK((left ? next.at(35.0).offset : -next.at(35.0).offset) <= 1.0);
}

TEST_CASE("Path shift: with no way at all, there is no shift", "[path_shift]")
{
  auto ground = stream_between(20.0, 80.0);
  ground.cost = [](double, double) -> std::optional<double> { return std::nullopt; };

  CHECK_FALSE(control::choose_shift(no_shift(), ground, {}, 0.0, window).has_value());
}

TEST_CASE("Path shift: ground that goes on past the window makes an early start pay", "[path_shift]")
{
  const auto stream = stream_between(window - 3.0, 200.0);
  CHECK(control::choose_shift(no_shift(), stream, {}, 0.0, window)->is_none());
  CHECK_FALSE(control::choose_shift(no_shift(), stream, { .look_beyond = 10.0 }, 0.0, window)->is_none());
}
