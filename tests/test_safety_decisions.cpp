#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>

#include "control/emergency_stop.hpp"
#include "control/estimate_monitor.hpp"
#include "control/estimate_switch.hpp"
#include "safety_decisions_reference.hpp"

using assured::Estimate;
using assured::EstimateStatuses;
using assured::MonitorState;
using assured::StopState;
using assured::SwitchLimits;
using assured::SwitchState;
using control::EstimateAction;
using control::Gear;

namespace {
using Double = std::numeric_limits<double>;
constexpr double not_a_number{ Double::quiet_NaN() };
constexpr double infinity{ Double::infinity() };
constexpr double period{ 0.02 };// [s]
constexpr SwitchLimits limits{ .silence = 0.1, .rest_speed = 0.1 };
constexpr EstimateStatuses all_aligned{ .position = 1, .heading = 1, .speed = 1 };

auto estimate_at(double time, double speed = 5.0) -> Estimate
{
  return { .present = 1, .valid_at = time, .x = speed * time, .speed = speed, .statuses = all_aligned };
}

// The members whose value the control side uses. The time is one of them.
constexpr std::array position_members{ &Estimate::x,
  &Estimate::y,
  &Estimate::odom_x,
  &Estimate::odom_y,
  &Estimate::odom_yaw,
  &Estimate::x_variance,
  &Estimate::y_variance,
  &Estimate::covariance };
constexpr std::array motion_members{ &Estimate::valid_at, &Estimate::yaw, &Estimate::speed };

auto number_that_is_not_finite() -> double { return GENERATE(not_a_number, -not_a_number, infinity, -infinity); }

struct SwitchStep
{
  const char* name;
  decltype(&reference_switch_step) step;
};
auto each_switch() -> SwitchStep
{
  return GENERATE(SwitchStep{ "reference", reference_switch_step },
    SwitchStep{ "Ada",
      [](const SwitchState& last, const Estimate& filter, const Estimate& backup, double now, const SwitchLimits& most) {
        return assured::estimate_switch_step(last, filter, backup, now, most);
      } });
}

struct MonitorStep
{
  const char* name;
  decltype(&reference_monitor_step) step;
};
auto each_monitor() -> MonitorStep
{
  return GENERATE(MonitorStep{ "reference", reference_monitor_step },
    MonitorStep{ "Ada", [](const MonitorState& last, const Estimate& estimate, double now, std::uint64_t stopped) {
                  return assured::estimate_monitor_step(last, estimate, now, stopped);
                } });
}

auto action_of(const assured::MonitorDecision& decision) -> EstimateAction
{
  return static_cast<EstimateAction>(decision.action);
}
}// namespace

TEST_CASE("Estimate switch: a filter whose value is not finite fails, whatever its status says", "[estimate_switch]")
{
  const auto choice = each_switch();
  CAPTURE(choice.name);
  const double bad = number_that_is_not_finite();
  const auto last = choice.step({}, estimate_at(1.0), estimate_at(1.0), 1.0, limits);
  REQUIRE(last.has_given == 1);

  const auto fails = [&](double Estimate::* member) {
    auto filter = estimate_at(1.0 + period);
    filter.*member = bad;
    const auto next = choice.step(last, filter, estimate_at(1.0 + period), 1.0 + period, limits);
    return next.uses_backup == 1 and next.gives == 1;
  };

  for (const auto member : position_members) { CHECK(fails(member)); }
  for (const auto member : motion_members) { CHECK(fails(member)); }
}

TEST_CASE("Estimate switch: a backup whose value is not finite does not take over", "[estimate_switch]")
{
  const auto choice = each_switch();
  CAPTURE(choice.name);
  const double bad = number_that_is_not_finite();
  const auto last = choice.step({}, estimate_at(1.0), estimate_at(1.0), 1.0, limits);
  auto filter = estimate_at(1.0 + period);
  filter.statuses.position = 3;

  const auto takes_over = [&](double Estimate::* member) {
    auto backup = estimate_at(1.0 + period);
    backup.*member = bad;
    return choice.step(last, filter, backup, 1.0 + period, limits).uses_backup == 1;
  };

  for (const auto member : position_members) { CHECK_FALSE(takes_over(member)); }
  for (const auto member : motion_members) { CHECK_FALSE(takes_over(member)); }
}

TEST_CASE("Estimate switch: a backup that is silent or has no usable speed does not keep the filter out",
  "[estimate_switch]")
{
  const auto choice = each_switch();
  CAPTURE(choice.name);
  const auto on_backup = [&] {
    const auto last = choice.step({}, estimate_at(1.0), estimate_at(1.0), 1.0, limits);
    auto filter = estimate_at(1.0 + period);
    filter.statuses.position = 3;
    return choice.step(last, filter, estimate_at(1.0 + period), 1.0 + period, limits);
  }();
  REQUIRE(on_backup.uses_backup == 1);
  const auto takes_filter = [&](double filter_speed, const Estimate& backup) {
    return choice.step(on_backup, estimate_at(2.0, filter_speed), backup, 2.0, limits).uses_backup == 0;
  };
  auto no_speed = estimate_at(2.0);
  no_speed.speed = not_a_number;

  CHECK(takes_filter(0.0, estimate_at(1.0 + period)));// silent, its last speed is 5 m/s
  CHECK(takes_filter(0.0, {}));
  CHECK(takes_filter(0.0, no_speed));
  CHECK_FALSE(takes_filter(0.0, estimate_at(2.0)));
  CHECK_FALSE(takes_filter(5.0, estimate_at(1.0 + period)));
}

TEST_CASE("Estimate switch: a filter whose time jumps between two values falls silent", "[estimate_switch]")
{
  const auto choice = each_switch();
  CAPTURE(choice.name);
  auto state = choice.step({}, estimate_at(1.0), estimate_at(1.0), 1.0, limits);
  for (int cycle = 1; cycle <= 10; ++cycle) {
    const double now = 1.0 + cycle * period;
    state = choice.step(state, estimate_at(cycle % 2 == 0 ? 1.0 : 0.9), estimate_at(now), now, limits);
  }

  CHECK(state.uses_backup == 1);
}

TEST_CASE("Estimate switch: after one time that is too far ahead, the backup takes over and the filter comes back at rest",
  "[estimate_switch]")
{
  const auto choice = each_switch();
  CAPTURE(choice.name);
  auto state = choice.step({}, estimate_at(1000.0), estimate_at(1.0), 1.0, limits);
  const auto drive = [&](int from, int to, double speed) {
    for (int cycle = from; cycle < to; ++cycle) {
      const double now = 1.0 + cycle * period;
      state = choice.step(state, estimate_at(now, speed), estimate_at(now, speed), now, limits);
    }
  };

  drive(1, 10, 5.0);
  CHECK(state.uses_backup == 1);
  drive(10, 12, 0.0);
  CHECK(state.uses_backup == 0);
}

TEST_CASE("Estimate switch: after one time that is too far ahead, a backup that is not in use works again",
  "[estimate_switch]")
{
  const auto choice = each_switch();
  CAPTURE(choice.name);
  auto state = choice.step({}, estimate_at(1.0), estimate_at(1000.0), 1.0, limits);
  auto filter = estimate_at(1.0 + period);
  filter.statuses.position = 3;

  state = choice.step(state, filter, estimate_at(1.0 + period), 1.0 + period, limits);

  CHECK(state.uses_backup == 1);
}

TEST_CASE("Estimate switch: with a clock or limits that are not usable, the estimate in use stays", "[estimate_switch]")
{
  const auto choice = each_switch();
  CAPTURE(choice.name);
  const double bad = number_that_is_not_finite();
  auto last = choice.step({}, estimate_at(1.0), estimate_at(1.0), 1.0, limits);
  auto filter = estimate_at(1.0 + period);
  filter.statuses.position = 3;
  const auto backup = estimate_at(1.0 + period);

  CHECK(choice.step(last, filter, backup, bad, limits).uses_backup == 0);
  CHECK(choice.step(last, filter, backup, 1.0 + period, { .silence = bad, .rest_speed = 0.1 }).uses_backup == 0);
  CHECK(choice.step(last, filter, backup, 1.0 + period, { .silence = 0.1, .rest_speed = bad }).uses_backup == 0);
}

TEST_CASE("Estimate switch: when the filter gives a number that is not finite, odom goes on", "[estimate_switch][odom]")
{
  control::EstimateSwitch estimates;
  const auto estimate = [](double time) { return control::exact_estimate({ .x = 5.0 * time, .speed = 5.0 }, time); };
  (void)estimates.choose(estimate(1.0), estimate(1.0), 1.0);
  auto broken = estimate(1.0 + period);
  broken.state.x = not_a_number;
  auto backup = estimate(1.0 + period);
  backup.state.y = 0.4;

  const auto chosen = estimates.choose(broken, backup, 1.0 + period);

  REQUIRE(estimates.uses_backup());
  const auto place = chosen->odom_to_map.inverse().apply({ chosen->state.x, chosen->state.y });
  CHECK(std::abs(place.x() - 5.0 * (1.0 + period)) < 1e-9);
  CHECK(std::abs(place.y()) < 1e-9);
}

TEST_CASE("Estimate monitor: before the first usable estimate, it waits, says what is missing and remembers nothing",
  "[estimate_monitor]")
{
  const auto monitor = each_monitor();
  CAPTURE(monitor.name);
  auto estimate = estimate_at(1.0);
  estimate.statuses = { .position = 3, .heading = 3, .speed = 3 };

  CHECK(action_of(monitor.step({}, estimate, 1.0, 0)) == EstimateAction::wait_for_position);
  estimate.statuses.position = 1;
  CHECK(action_of(monitor.step({}, estimate, 1.0, 0)) == EstimateAction::wait_for_heading);
  estimate.statuses.heading = 0;
  const auto waiting = monitor.step({}, estimate, 1.0, 0);
  CHECK(action_of(waiting) == EstimateAction::wait_for_speed);
  CHECK(waiting.state == MonitorState{});
  estimate.statuses.speed = 2;
  const auto started = monitor.step({}, estimate, 1.0, 0);
  CHECK(action_of(started) == EstimateAction::use);
  CHECK(started.state.has_driven == 1);
}

TEST_CASE("Estimate monitor: a position that is not finite, or whose covariance is not, is carried on",
  "[estimate_monitor]")
{
  const auto monitor = each_monitor();
  CAPTURE(monitor.name);
  const double bad = number_that_is_not_finite();
  const auto last = monitor.step({}, estimate_at(1.0), 1.0, 0).state;

  for (const auto member : position_members) {
    auto estimate = estimate_at(1.0 + period);
    estimate.*member = bad;
    const auto decision = monitor.step(last, estimate, 1.0 + period, 0);
    CHECK(action_of(decision) == EstimateAction::use_without_position);
    CHECK(decision.statuses == EstimateStatuses{ .position = 3, .heading = 1, .speed = 1 });
  }
}

TEST_CASE("Estimate monitor: a speed, a heading or a time that is not finite is a lost state", "[estimate_monitor]")
{
  const auto monitor = each_monitor();
  CAPTURE(monitor.name);
  const double bad = number_that_is_not_finite();
  const auto last = monitor.step({}, estimate_at(1.0), 1.0, 0).state;

  for (const auto member : motion_members) {
    auto estimate = estimate_at(1.0 + period);
    estimate.*member = bad;
    CHECK(action_of(monitor.step(last, estimate, 1.0 + period, 0)) == EstimateAction::carry_on);
  }
}

TEST_CASE("Estimate monitor: a clock that is not usable or goes back is a lost state", "[estimate_monitor]")
{
  const auto monitor = each_monitor();
  CAPTURE(monitor.name);
  const auto last = monitor.step({}, estimate_at(1.0), 1.0, 0).state;
  const double now = GENERATE(not_a_number, infinity, -infinity, Double::max(), 1.0 - period);

  CHECK(action_of(monitor.step(last, estimate_at(1.0 + period), now, 0)) == EstimateAction::carry_on);
}

TEST_CASE("Estimate monitor: an estimate that stands still is lost from the timeout on", "[estimate_monitor]")
{
  const auto monitor = each_monitor();
  CAPTURE(monitor.name);
  const auto last = monitor.step({}, estimate_at(1.0), 0.0, 0).state;

  CHECK(action_of(monitor.step(last, estimate_at(1.0), std::nextafter(0.3, 0.0), 0)) == EstimateAction::use);
  CHECK(action_of(monitor.step(last, estimate_at(1.0), 0.3, 0)) == EstimateAction::carry_on);
  CHECK(action_of(monitor.step(last, estimate_at(1.1), 0.3, 0)) == EstimateAction::use);
}

TEST_CASE("Estimate monitor: an estimate whose time goes back is not newer, and is lost from the timeout on",
  "[estimate_monitor]")
{
  const auto monitor = each_monitor();
  CAPTURE(monitor.name);
  const auto last = monitor.step({}, estimate_at(1.0), 0.0, 0).state;
  const auto back = monitor.step(last, estimate_at(0.8), 0.2, 0);

  CHECK(action_of(back) == EstimateAction::use);
  CHECK(action_of(monitor.step(back.state, estimate_at(0.9), 0.3, 0)) == EstimateAction::carry_on);
}

TEST_CASE("Estimate monitor: after one time that is too far ahead, the release of the emergency stop ends the loss",
  "[estimate_monitor]")
{
  const auto monitor = each_monitor();
  CAPTURE(monitor.name);
  auto state = monitor.step({}, estimate_at(1000.0), 1.0, 0).state;
  state = monitor.step(state, estimate_at(1.3), 1.3, 0).state;
  REQUIRE(state.is_blind == 1);

  const auto stopped = monitor.step(state, estimate_at(1.35), 1.35, 1);
  CHECK(action_of(stopped) == EstimateAction::carry_on);
  const auto released = monitor.step(stopped.state, estimate_at(1.4), 1.4, 0);
  CHECK(action_of(released) == EstimateAction::use);
  CHECK(action_of(monitor.step(released.state, estimate_at(1.45), 1.45, 0)) == EstimateAction::use);
}

TEST_CASE("Estimate monitor: the release does not end the loss of an estimate that still stands still",
  "[estimate_monitor]")
{
  const auto monitor = each_monitor();
  CAPTURE(monitor.name);
  auto state = monitor.step({}, estimate_at(1.0), 1.0, 0).state;
  state = monitor.step(state, estimate_at(1.0), 1.3, 0).state;
  REQUIRE(state.is_blind == 1);

  CHECK(action_of(monitor.step(state, estimate_at(1.0), 1.35, 0)) == EstimateAction::carry_on);
}

TEST_CASE("Estimate monitor: a position that initializes is not usable, and a heading that does is",
  "[estimate_monitor]")
{
  const auto monitor = each_monitor();
  CAPTURE(monitor.name);
  auto no_position = estimate_at(1.0);
  no_position.statuses.position = 0;
  auto new_heading = estimate_at(1.0);
  new_heading.statuses.heading = 0;

  CHECK(action_of(monitor.step({}, no_position, 1.0, 0)) == EstimateAction::wait_for_position);
  CHECK(action_of(monitor.step({}, new_heading, 1.0, 0)) == EstimateAction::use);
  CHECK(control::is_position_lost(
    false, control::EstimateStatus::initializing, 0.0, { .slowing = 2.5, .most = 5.0 }));
}

TEST_CASE("Estimate monitor: after a loss, a good estimate counts only from the release of the emergency stop",
  "[estimate_monitor]")
{
  const auto monitor = each_monitor();
  CAPTURE(monitor.name);
  const auto started = monitor.step({}, estimate_at(1.0), 1.0, 0).state;
  const auto lost = monitor.step(started, estimate_at(not_a_number), 1.0 + period, 0).state;
  REQUIRE(lost.is_blind == 1);
  const auto good = estimate_at(1.0 + 2.0 * period);

  CHECK(action_of(monitor.step(lost, good, 1.0 + 2.0 * period, 1)) == EstimateAction::carry_on);
  CHECK(action_of(monitor.step(lost, good, 1.0 + 2.0 * period, 0)) == EstimateAction::use);
}

TEST_CASE("A position in dead reckoning is lost past the most deviation, and back below the slowing one",
  "[estimate_monitor]")
{
  const control::PositionLossLimits loss{ .slowing = 2.5, .most = 5.0 };
  using control::EstimateStatus;
  using control::is_position_lost;

  CHECK_FALSE(is_position_lost(false, EstimateStatus::dead_reckoning, 5.0, loss));
  CHECK(is_position_lost(false, EstimateStatus::dead_reckoning, 5.1, loss));
  CHECK(is_position_lost(true, EstimateStatus::dead_reckoning, 2.6, loss));
  CHECK_FALSE(is_position_lost(true, EstimateStatus::dead_reckoning, 2.5, loss));
  CHECK_FALSE(is_position_lost(true, EstimateStatus::aligned, 50.0, loss));
  CHECK(is_position_lost(false, EstimateStatus::invalid, 0.0, loss));
}

TEST_CASE("In dead reckoning, a deviation or a limit that is not finite counts as a lost position", "[estimate_monitor]")
{
  using control::EstimateStatus;
  using control::is_position_lost;
  const double bad = number_that_is_not_finite();

  CHECK(is_position_lost(false, EstimateStatus::dead_reckoning, bad, { .slowing = 2.5, .most = 5.0 }));
  CHECK(is_position_lost(false, EstimateStatus::dead_reckoning, 1.0, { .slowing = 2.5, .most = bad }));
}

TEST_CASE("Emergency stop latch: only the release ends the stop, and the gear stays Park", "[estop]")
{
  control::EmergencyStopLatch latch;
  REQUIRE(latch.gear() == Gear::drive);

  latch.engage(control::EmergencyStopCause::state_lost);
  latch.request(Gear::drive);
  latch.report_solve(1.0, true, 0.5);
  latch.engage(control::EmergencyStopCause::operator_command);
  CHECK(latch.is_latched());
  CHECK(latch.gear() == Gear::park);
  CHECK(latch.cause() == control::EmergencyStopCause::state_lost);

  latch.release();
  CHECK_FALSE(latch.is_latched());
  CHECK_FALSE(latch.cause().has_value());
  CHECK(latch.gear() == Gear::park);
  latch.request(Gear::drive);
  CHECK(latch.gear() == Gear::drive);
}

TEST_CASE("Emergency stop latch: a release without a stop keeps the gear", "[estop]")
{
  control::EmergencyStopLatch latch;

  latch.release();

  CHECK(latch.gear() == Gear::drive);
}

TEST_CASE("Emergency stop latch: solves that fail at a time that is not a number engage the stop at once", "[estop]")
{
  const double bad = number_that_is_not_finite();
  control::EmergencyStopLatch no_time;
  control::EmergencyStopLatch no_failure_time;

  no_time.report_solve(bad, false, 0.5);
  no_failure_time.report_solve(1.0, false, bad);

  CHECK(no_time.cause() == control::EmergencyStopCause::solver_failures);
  CHECK(no_failure_time.cause() == control::EmergencyStopCause::solver_failures);
}

namespace {
class RandomValues
{
public:
  explicit RandomValues(std::uint32_t seed) : random_{ seed } {}

  auto chance(double share) -> bool { return std::bernoulli_distribution{ share }(random_); }
  auto between(double low, double high) -> double { return std::uniform_real_distribution<double>{ low, high }(random_); }
  auto below(std::uint64_t end) -> std::uint64_t
  {
    return std::uniform_int_distribution<std::uint64_t>{ 0, end - 1 }(random_);
  }
  auto any_bits() -> std::uint64_t { return random_(); }

  // `usual`, or now and then any bits or a special value.
  auto or_strange(double usual, double share) -> double
  {
    if (not chance(share)) { return usual; }
    if (chance(0.5)) { return std::bit_cast<double>(any_bits()); }
    constexpr std::array special{ not_a_number, infinity, -infinity, 0.0, -0.0, Double::denorm_min(), Double::max(),
      Double::lowest(), 1.0e12, 1.1e12 };
    return special.at(below(special.size()));
  }
  auto or_strange(std::uint64_t usual, double share) -> std::uint64_t
  {
    if (not chance(share)) { return usual; }
    return chance(0.5) ? any_bits() : below(6);
  }

  // Aligned for most of the time.
  auto status() -> std::uint64_t { return chance(0.95) ? 1 : below(4); }

  auto estimate(double valid_at, double speed, double strange) -> Estimate
  {
    return { .present = or_strange(chance(0.99) ? std::uint64_t{ 1 } : std::uint64_t{ 0 }, strange),
      .valid_at = or_strange(valid_at, strange),
      .x = or_strange(between(-100.0, 100.0), strange),
      .y = or_strange(between(-100.0, 100.0), strange),
      .yaw = or_strange(between(-3.0, 3.0), strange),
      .speed = or_strange(speed, strange),
      .odom_x = or_strange(0.0, strange),
      .odom_y = or_strange(0.0, strange),
      .odom_yaw = or_strange(0.0, strange),
      .x_variance = or_strange(0.01, strange),
      .y_variance = or_strange(0.01, strange),
      .covariance = or_strange(0.0, strange),
      .statuses = { .position = or_strange(status(), strange),
        .heading = or_strange(status(), strange),
        .speed = or_strange(status(), strange) } };
  }

private:
  std::mt19937_64 random_;
};

// How much of a random drive has strange values: none, a few, or many.
auto strange_share(std::uint32_t seed) -> double { return std::array{ 0.0, 0.001, 0.05 }.at(seed % 3); }
}// namespace

TEST_CASE("Estimate switch: the reference and the step in Ada agree on random sequences", "[estimate_switch]")
{
  int to_backup = 0;
  int to_filter = 0;
  for (std::uint32_t seed = 0; seed < 3'000; ++seed) {
    RandomValues random{ seed };
    const double strange = strange_share(seed);
    const SwitchLimits usual{ .silence = random.or_strange(random.between(0.05, 0.2), strange),
      .rest_speed = random.or_strange(0.1, strange) };
    SwitchState state{};
    double time = random.between(0.0, 100.0);
    double filter_time = time;
    double backup_time = time;
    bool filter_silent = false;
    bool backup_silent = false;
    double speed = 5.0;
    for (int cycle = 0; cycle < 300; ++cycle) {
      time += random.between(0.001, 0.04);
      if (random.chance(0.03)) { filter_silent = not filter_silent; }
      if (random.chance(0.01)) { backup_silent = not backup_silent; }
      if (random.chance(0.03)) { speed = random.chance(0.5) ? random.between(-0.09, 0.09) : 5.0; }
      if (not filter_silent) { filter_time = time; }
      if (not backup_silent) { backup_time = time - 0.02; }
      const auto jump = [&] { return random.chance(0.002) ? random.between(-1.0, 50.0) : 0.0; };
      const auto filter = random.estimate(filter_time + jump(), speed, strange);
      const auto backup = random.estimate(backup_time + jump(), speed, strange);
      const double now = random.or_strange(time, strange);
      if (random.chance(strange)) { state.has_given = random.any_bits(); }
      if (random.chance(strange)) { state.filter.seen_at = random.any_bits(); }

      const auto reference = reference_switch_step(state, filter, backup, now, usual);
      const auto proven = assured::estimate_switch_step(state, filter, backup, now, usual);

      if (reference != proven) {
        CAPTURE(seed, cycle, reference.uses_backup, proven.uses_backup, reference.gives, proven.gives);
        FAIL("the two steps differ");
      }
      to_backup += state.uses_backup == 0 and proven.uses_backup == 1 ? 1 : 0;
      to_filter += state.uses_backup == 1 and proven.uses_backup == 0 ? 1 : 0;
      state = proven;
    }
  }
  CHECK(to_backup > 1000);
  CHECK(to_filter > 1000);
}

TEST_CASE("Estimate monitor: the reference and the step in Ada agree on random sequences", "[estimate_monitor]")
{
  std::array<int, 6> actions{};
  for (std::uint32_t seed = 0; seed < 3'000; ++seed) {
    RandomValues random{ seed };
    const double strange = strange_share(seed);
    MonitorState state{};
    std::uint64_t stopped = 0;
    double time = random.between(0.0, 100.0);
    double valid_at = time;
    bool silent = false;
    for (int cycle = 0; cycle < 300; ++cycle) {
      time += random.chance(0.001) ? -0.1 : random.between(0.001, 0.1);
      if (random.chance(0.05)) { silent = not silent; }
      if (random.chance(0.1)) { stopped = 0; }
      if (not silent) { valid_at = time; }
      const double jump = random.chance(0.002) ? random.between(-1.0, 50.0) : 0.0;
      const auto estimate = random.estimate(valid_at + jump, 5.0, strange);
      const double now = random.or_strange(time, strange);
      if (random.chance(strange)) { state.newest.seen_at = random.any_bits(); }

      const auto reference = reference_monitor_step(state, estimate, now, stopped);
      const auto proven = assured::estimate_monitor_step(state, estimate, now, stopped);

      if (reference != proven) {
        CAPTURE(seed, cycle, reference.action, proven.action);
        FAIL("the two steps differ");
      }
      ++actions.at(proven.action);
      if (proven.action == 5) { stopped = 1; }
      state = proven.state;
      if (random.chance(0.01)) { state = {}; }
    }
  }
  for (const int count : actions) { CHECK(count > 100); }
}

TEST_CASE("The reference and Ada agree on random positions in dead reckoning", "[estimate_monitor]")
{
  RandomValues random{ 1 };
  for (int trial = 0; trial < 200'000; ++trial) {
    const bool was_lost = random.chance(0.5);
    const auto status = random.or_strange(random.below(4), 0.05);
    const double deviation = random.or_strange(random.between(0.0, 8.0), 0.05);
    const double slowing = random.or_strange(2.5, 0.02);
    const double most = random.or_strange(5.0, 0.02);
    if (reference_position_lost(was_lost, status, deviation, slowing, most)
        != assured::position_lost(was_lost, status, deviation, slowing, most)) {
      CAPTURE(was_lost, status, deviation, slowing, most);
      FAIL("the two differ");
    }
  }
}

TEST_CASE("Emergency stop latch: the reference and Ada agree on random sequences", "[estop]")
{
  int engaged_by_solves = 0;
  for (std::uint32_t seed = 0; seed < 3'000; ++seed) {
    RandomValues random{ seed };
    const double strange = strange_share(seed);
    StopState state{ .gear = 1 };
    double time = 0.0;
    bool fails = false;
    for (int event = 0; event < 300; ++event) {
      time += random.between(0.0, 0.1);
      if (random.chance(0.05)) { fails = not fails; }
      if (random.chance(strange)) {
        state = { .gear = random.or_strange(state.gear, 0.5),
          .latched = random.or_strange(state.latched, 0.5),
          .cause = state.cause,
          .failing = random.or_strange(state.failing, 0.5),
          .failing_since = random.or_strange(state.failing_since, 0.5) };
      }
      StopState reference{};
      StopState proven{};
      const auto kind = random.below(40);
      if (kind == 0) {
        const auto cause = random.or_strange(random.below(3), strange);
        reference = reference_engage(state, cause);
        proven = assured::engage_stop(state, cause);
      } else if (kind == 1) {
        reference = reference_release(state);
        proven = assured::release_stop(state);
      } else if (kind < 4) {
        const auto gear = random.or_strange(random.below(2), strange);
        reference = reference_request_gear(state, gear);
        proven = assured::request_gear(state, gear);
      } else {
        const double measured_at = random.or_strange(time, strange);
        const double failure_time = random.or_strange(0.5, strange);
        reference = reference_report_solve(state, measured_at, not fails, failure_time);
        proven = assured::report_solve(state, measured_at, not fails, failure_time);
        engaged_by_solves += state.latched == 0 and proven.latched == 1 ? 1 : 0;
      }
      if (reference != proven) {
        CAPTURE(seed, event, kind);
        FAIL("the two differ");
      }
      state = proven;
    }
  }
  CHECK(engaged_by_solves > 1000);
}
