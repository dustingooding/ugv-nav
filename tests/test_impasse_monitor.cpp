#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <optional>
#include <vector>

#include "control/impasse_monitor.hpp"

using Catch::Approx;

namespace {
constexpr double period = 0.05;

auto monitor() -> control::ImpasseMonitor
{
  return control::ImpasseMonitor{ { .stall_time = 5.0,
    .stall_distance = 0.5,
    .least_asked_speed = 0.2,
    .slide_growth = 0.5 } };
}

// The reports of `seconds` of cycles that start at `start` and give each cycle the observation of `observe`.
template<typename Observe>
auto run(control::ImpasseMonitor& monitor, double start, double seconds, const Observe& observe)
  -> std::vector<control::ImpasseEvidence>
{
  std::vector<control::ImpasseEvidence> reports;
  for (double t = start; t < start + seconds; t += period) {
    if (const auto report = monitor.observe(observe(t))) { reports.push_back(*report); }
  }
  return reports;
}

// A vehicle at `traveled` along its path that the reference asks to move at 1 m/s, on its path.
auto stuck_at(double traveled, double grade) -> control::ImpasseObservation
{
  return { .time = 0.0,
    .traveled = traveled,
    .cross_track = 0.0,
    .asked_speed = 1.0,
    .at_speed_floor = false,
    .grade = grade,
    .learned_grip = 3.5,
    .learned_resistance = 2.4 };
}
}// namespace

TEST_CASE("Impasse monitor reports a stall when the vehicle makes no progress while the reference asks it to move",
  "[impasse]")
{
  auto watcher = monitor();

  const auto reports = run(watcher, 0.0, 6.0, [](double t) {
    auto observation = stuck_at(42.0, 0.35);
    observation.time = t;
    return observation;
  });

  REQUIRE(reports.size() == 1);
  CHECK(reports.front().kind == control::ImpasseEvidenceKind::stall);
  CHECK(reports.front().time == Approx(5.0).margin(period));
  CHECK(reports.front().traveled == Approx(42.0));
  CHECK(reports.front().grade == Approx(0.35));
  CHECK(reports.front().learned_grip == Approx(3.5));
  CHECK(reports.front().learned_resistance == Approx(2.4));
}

TEST_CASE("Impasse monitor reports no stall while the vehicle makes progress", "[impasse]")
{
  auto watcher = monitor();

  const auto reports = run(watcher, 0.0, 20.0, [](double t) {
    auto observation = stuck_at(0.2 * t, 0.0);
    observation.time = t;
    return observation;
  });

  CHECK(reports.empty());
}

TEST_CASE("Impasse monitor reports nothing while the reference asks the vehicle to stand at the end of its route",
  "[impasse]")
{
  auto watcher = monitor();

  const auto reports = run(watcher, 0.0, 20.0, [](double t) {
    auto observation = stuck_at(10.0, 0.0);
    observation.time = t;
    observation.asked_speed = 0.0;
    observation.route_goes_on = false;
    return observation;
  });

  CHECK(reports.empty());
}

TEST_CASE("Impasse monitor reports no stall at the end of its route, where the reference closes a gap within tolerance",
  "[impasse]")
{
  auto watcher = monitor();

  const auto reports = run(watcher, 0.0, 20.0, [](double t) {
    auto observation = stuck_at(99.8, 0.0);
    observation.time = t;
    observation.route_goes_on = false;
    return observation;
  });

  CHECK(reports.empty());
}

TEST_CASE("Impasse monitor reports the vehicle held when the reference asks it to stand while its route goes on",
  "[impasse]")
{
  auto watcher = monitor();

  const auto reports = run(watcher, 0.0, 20.0, [](double t) {
    auto observation = stuck_at(10.0, 0.0);
    observation.time = t;
    observation.asked_speed = 0.0;
    return observation;
  });

  REQUIRE(reports.size() == 1);
  CHECK(reports.front().kind == control::ImpasseEvidenceKind::held);
  CHECK(reports.front().time == Approx(5.0).margin(period));
  CHECK(reports.front().traveled == Approx(10.0));
}

TEST_CASE("Impasse monitor reports one held vehicle for each stop, while the reference asks for speed in short bursts",
  "[impasse]")
{
  auto watcher = monitor();
  const auto held = [](double t) {
    auto observation = stuck_at(10.0, 0.0);
    observation.time = t;
    observation.asked_speed = 0.0;
    return observation;
  };
  const auto asked = [](double t) {
    auto observation = stuck_at(10.0, 0.0);
    observation.time = t;
    return observation;
  };

  auto reports = run(watcher, 0.0, 6.0, held);
  const auto burst = run(watcher, 6.0, 1.0, asked);
  const auto again = run(watcher, 7.0, 6.0, held);

  CHECK(reports.size() == 1);
  CHECK(burst.empty());
  CHECK(again.empty());
}

TEST_CASE("Impasse monitor reports a stall after a held vehicle is asked to move and stays where it is", "[impasse]")
{
  auto watcher = monitor();
  const auto held = run(watcher, 0.0, 6.0, [](double t) {
    auto observation = stuck_at(10.0, 0.0);
    observation.time = t;
    observation.asked_speed = 0.0;
    return observation;
  });

  const auto stalled = run(watcher, 6.0, 6.0, [](double t) {
    auto observation = stuck_at(10.0, 0.0);
    observation.time = t;
    return observation;
  });

  REQUIRE(held.size() == 1);
  CHECK(held.front().kind == control::ImpasseEvidenceKind::held);
  REQUIRE(stalled.size() == 1);
  CHECK(stalled.front().kind == control::ImpasseEvidenceKind::stall);
  CHECK(stalled.front().time == Approx(11.0).margin(period));
}

TEST_CASE("Impasse monitor reports one stall for each time the vehicle stops", "[impasse]")
{
  auto watcher = monitor();
  const auto stuck = [](double traveled) {
    return [traveled](double t) {
      auto observation = stuck_at(traveled, 0.0);
      observation.time = t;
      return observation;
    };
  };

  auto reports = run(watcher, 0.0, 20.0, stuck(10.0));
  const auto moved = run(watcher, 20.0, 5.0, [](double t) {
    auto observation = stuck_at(10.0 + (t - 20.0), 0.0);
    observation.time = t;
    return observation;
  });
  const auto again = run(watcher, 25.0, 6.0, stuck(15.0));

  CHECK(reports.size() == 1);
  CHECK(moved.empty());
  REQUIRE(again.size() == 1);
  CHECK(again.front().traveled == Approx(15.0));
}

TEST_CASE("Impasse monitor reports a slide off when the cross-track error grows at the speed floor", "[impasse]")
{
  auto watcher = monitor();

  const auto reports = run(watcher, 0.0, 4.0, [](double t) {
    return control::ImpasseObservation{ .time = t,
      .traveled = 2.0 * t,
      .cross_track = 5.0 + 0.2 * t,
      .asked_speed = 0.5,
      .at_speed_floor = true,
      .grade = 0.0,
      .learned_grip = 1.2 };
  });

  REQUIRE(reports.size() == 1);
  CHECK(reports.front().kind == control::ImpasseEvidenceKind::slide_off);
  CHECK(reports.front().time == Approx(2.5).margin(period));
  CHECK(reports.front().cross_track == Approx(5.5).margin(0.02));
}

TEST_CASE("Impasse monitor reports no slide off while the cross-track error shrinks at the speed floor", "[impasse]")
{
  auto watcher = monitor();

  const auto reports = run(watcher, 0.0, 10.0, [](double t) {
    return control::ImpasseObservation{ .time = t,
      .traveled = 2.0 * t,
      .cross_track = 8.0 - 0.3 * t,
      .asked_speed = 0.5,
      .at_speed_floor = true,
      .grade = 0.0,
      .learned_grip = 1.2 };
  });

  CHECK(reports.empty());
}

TEST_CASE("Impasse monitor reports no slide off away from the speed floor", "[impasse]")
{
  auto watcher = monitor();

  const auto reports = run(watcher, 0.0, 10.0, [](double t) {
    return control::ImpasseObservation{ .time = t,
      .traveled = 2.0 * t,
      .cross_track = 1.0 + 0.2 * t,
      .asked_speed = 2.0,
      .at_speed_floor = false,
      .grade = 0.0,
      .learned_grip = 1.2 };
  });

  CHECK(reports.empty());
}

TEST_CASE("Impasse monitor reports a new slide off after the vehicle leaves the speed floor and comes back", "[impasse]")
{
  auto watcher = monitor();
  const auto sliding = [](double start) {
    return [start](double t) {
      return control::ImpasseObservation{ .time = t,
        .traveled = 2.0 * t,
        .cross_track = 5.0 + 0.2 * (t - start),
        .asked_speed = 0.5,
        .at_speed_floor = true,
        .grade = 0.0,
        .learned_grip = 1.2 };
    };
  };

  const auto first = run(watcher, 0.0, 6.0, sliding(0.0));
  const auto back = run(watcher, 6.0, 2.0, [](double t) {
    return control::ImpasseObservation{ .time = t,
      .traveled = 2.0 * t,
      .cross_track = 0.5,
      .asked_speed = 2.0,
      .at_speed_floor = false,
      .grade = 0.0,
      .learned_grip = 1.2 };
  });
  const auto second = run(watcher, 8.0, 6.0, sliding(8.0));

  CHECK(first.size() == 1);
  CHECK(back.empty());
  CHECK(second.size() == 1);
}
