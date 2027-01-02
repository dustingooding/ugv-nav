#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include "command_gate_reference.hpp"
#include "control/command_gate.hpp"

using Catch::Approx;
using control::CommandGate;
using control::CommandGateLimits;
using control::GateInput;
using control::GateMode;
using control::GateState;
using control::GuidedCommand;

namespace {
using Double = std::numeric_limits<double>;
constexpr double not_a_number{ Double::quiet_NaN() };
constexpr double infinity{ Double::infinity() };

constexpr CommandGateLimits limits{ .most_speed = 4.0,
  .most_yaw_rate = 2.0,
  .most_yaw_acceleration = 10.0,
  .stop_deceleration = 2.0,
  .command_timeout = 0.3,
  .period = 0.05 };

constexpr double now{ 100.0 };
constexpr double period{ 0.0625 };// exact in binary, so that the expected values are exact

struct Step
{
  const char* name;
  auto (*step)(const GateState&, const GateInput&, const CommandGateLimits&) -> GateState;
};

// Each contract test runs on the reference and on the proven step.
auto each_step() -> Step
{
  return GENERATE(Step{ "reference", reference_gate_step }, Step{ "Ada", control::gate_step });
}

auto passing(GuidedCommand command) -> GateState
{
  return { .command = command, .time = now - period, .mode = GateMode::passing };
}

auto stopping(GuidedCommand command) -> GateState
{
  return { .command = command, .time = now - period, .mode = GateMode::stopping };
}

auto fresh(GuidedCommand command) -> GateInput { return { .command = command, .command_time = now, .now = now }; }
}// namespace

TEST_CASE("Command gate: a valid command within the limits passes unchanged", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const GuidedCommand command{ .speed = 3.7, .yaw_rate = -0.4 };

  const auto state = gate.step(passing({ .speed = 3.0, .yaw_rate = -0.1 }), fresh(command), limits);

  CHECK(state == GateState{ .command = command, .time = now, .mode = GateMode::passing });
}

TEST_CASE("Command gate: the speed has no rate limit, so an urgent stop passes unchanged", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  const auto state = gate.step(passing({ .speed = 4.0 }), fresh({ .speed = 0.0 }), limits);

  CHECK(state.command.speed == 0.0);
  CHECK(state.mode == GateMode::passing);
}

TEST_CASE("Command gate: the first command gets the range limits only", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  CHECK(gate.step({}, fresh({ .speed = 3.0, .yaw_rate = 1.9 }), limits).command
        == GuidedCommand{ .speed = 3.0, .yaw_rate = 1.9 });
  CHECK(gate.step({}, fresh({ .speed = 9.0, .yaw_rate = -5.0 }), limits).command
        == GuidedCommand{ .speed = 4.0, .yaw_rate = -2.0 });
}

TEST_CASE("Command gate: a valid command outside the ranges becomes the nearest within them", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  const auto fast = gate.step(passing({ .yaw_rate = 1.9 }), fresh({ .speed = Double::max(), .yaw_rate = 2.1 }), limits);
  CHECK(fast.command == GuidedCommand{ .speed = 4.0, .yaw_rate = 2.0 });
  CHECK(fast.mode == GateMode::passing);
  CHECK(gate.step(passing({}), fresh({ .speed = -0.3 }), limits).command.speed == 0.0);
}

TEST_CASE("Command gate: the yaw rate changes at most by the limit times the elapsed time", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const double most_change = limits.most_yaw_acceleration * period;

  CHECK(gate.step(passing({ .yaw_rate = 0.5 }), fresh({ .yaw_rate = 2.0 }), limits).command.yaw_rate
        == 0.5 + most_change);
  CHECK(gate.step(passing({ .yaw_rate = 0.5 }), fresh({ .yaw_rate = -2.0 }), limits).command.yaw_rate
        == 0.5 - most_change);
}

TEST_CASE("Command gate: after a long pause of the caller, the yaw rate changes at most as in one command timeout",
  "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  auto slow_limits = limits;
  slow_limits.most_yaw_acceleration = 1.0;
  auto last = passing({});
  last.time = now - 10.0;

  CHECK(gate.step(last, fresh({ .yaw_rate = 2.0 }), slow_limits).command.yaw_rate == limits.command_timeout);
}

TEST_CASE("Command gate: a command that is not finite starts the stop", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const double bad = GENERATE(not_a_number, -not_a_number, Double::signaling_NaN(), infinity, -infinity);
  const auto last = passing({ .speed = 3.0, .yaw_rate = 0.6 });
  const GateState expected{ .command = { .speed = 2.875, .yaw_rate = 0.6 * (2.875 / 3.0) },
    .time = now,
    .mode = GateMode::stopping };

  CHECK(gate.step(last, fresh({ .speed = bad, .yaw_rate = 0.6 }), limits) == expected);
  CHECK(gate.step(last, fresh({ .speed = 3.0, .yaw_rate = bad }), limits) == expected);
}

TEST_CASE("Command gate: a command counts until its timeout, and an older one starts the stop", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const auto last = passing({ .speed = 3.0 });
  auto input = fresh({ .speed = 3.5 });

  input.command_time = now - 0.25;
  CHECK(gate.step(last, input, limits).command.speed == 3.5);
  input.command_time = now - 0.31;
  const auto stopped = gate.step(last, input, limits);
  CHECK(stopped.command.speed == 2.875);
  CHECK(stopped.mode == GateMode::stopping);
}

TEST_CASE("Command gate: a command from the future, or with a time that is not a number, starts the stop",
  "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  auto input = fresh({ .speed = 3.5 });
  input.command_time = GENERATE(now + 0.001, not_a_number, infinity, -infinity, Double::lowest());

  const auto state = gate.step(passing({ .speed = 3.0 }), input, limits);

  CHECK(state.command.speed == 2.875);
  CHECK(state.mode == GateMode::stopping);
}

TEST_CASE("Command gate: a clock that does not move forward starts the stop, which goes on by the stated period",
  "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const auto last = passing({ .speed = 3.0 });
  auto input = fresh({ .speed = 3.0 });
  input.now = GENERATE_COPY(last.time, last.time - 1.0, not_a_number, infinity, Double::max());
  input.command_time = input.now;

  auto state = gate.step(last, input, limits);
  CHECK(state.mode == GateMode::stopping);
  CHECK(state.command.speed == Approx(2.9));
  CHECK(std::isfinite(state.time));

  input.now = input.command_time = not_a_number;
  state = gate.step(state, input, limits);
  CHECK(state.command.speed == Approx(2.8));
}

TEST_CASE("Command gate: the stop keeps the curvature and ends at rest", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  auto state = passing({ .speed = 3.0, .yaw_rate = 0.6 });
  constexpr double curvature = 0.2;
  int steps = 0;
  while (state.command.speed > 0.0 and steps < 100) {
    state = gate.step(state, { .command = { .speed = not_a_number }, .now = state.time + period }, limits);
    ++steps;
    CHECK(state.command.yaw_rate == Approx(curvature * state.command.speed).margin(1e-12));
  }

  CHECK(steps == 24);// 3 m/s at 2 m/s², in steps of 0.0625 s
  CHECK(state.command == GuidedCommand{});
}

TEST_CASE("Command gate: the limit of the yaw rate's change also holds in the stop", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  auto slow_limits = limits;
  slow_limits.most_yaw_acceleration = 0.5;

  const auto state =
    gate.step(passing({ .speed = 0.125, .yaw_rate = 1.0 }), fresh({ .speed = not_a_number }), slow_limits);

  CHECK(state.command == GuidedCommand{ .speed = 0.0, .yaw_rate = 1.0 - 0.5 * period });
}

TEST_CASE("Command gate: in the stop, a faster command does not raise the speed, and a slower one brakes harder",
  "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const auto last = stopping({ .speed = 2.0, .yaw_rate = 0.4 });

  const auto ramp = gate.step(last, fresh({ .speed = 4.0, .yaw_rate = 0.4 }), limits);
  CHECK(ramp.command.speed == 1.875);
  CHECK(ramp.mode == GateMode::stopping);
  const auto harder = gate.step(last, fresh({ .speed = 1.0, .yaw_rate = 0.4 }), limits);
  CHECK(harder.command == GuidedCommand{ .speed = 1.0, .yaw_rate = 0.2 });
  CHECK(harder.mode == GateMode::stopping);
}

TEST_CASE("Command gate: only a release at rest with a valid command ends the stop", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  auto input = fresh({ .speed = 1.0 });

  CHECK(gate.step(stopping({}), input, limits).command.speed == 0.0);
  input.release = true;
  const auto moving = gate.step(stopping({ .speed = 2.0 }), input, limits);
  CHECK(moving.mode == GateMode::stopping);
  CHECK(moving.command.speed == 1.0);// the slower valid command
  const auto released = gate.step(stopping({}), input, limits);
  CHECK(released.mode == GateMode::passing);
  CHECK(released.command.speed == 1.0);
  input.command.speed = not_a_number;
  CHECK(gate.step(stopping({}), input, limits).mode == GateMode::stopping);
}

namespace {
constexpr auto both_ways = [] {
  auto both = limits;
  both.most_reverse_speed = 1.5;
  return both;
}();
}// namespace

TEST_CASE("Command gate: in reverse, a valid command within the limits passes unchanged, and a faster one gets the limit",
  "[command_gate][reverse]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const GuidedCommand command{ .speed = -1.25, .yaw_rate = 0.3 };

  CHECK(gate.step({}, fresh(command), both_ways).command == command);
  CHECK(gate.step(passing({ .speed = -1.0, .yaw_rate = 0.3 }), fresh(command), both_ways).command == command);
  CHECK(gate.step(passing({ .speed = -1.0 }), fresh({ .speed = -3.0 }), both_ways).command.speed == -1.5);
}

TEST_CASE("Command gate: a command for the other direction first gives no speed", "[command_gate][reverse]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  const auto from_forward = gate.step(passing({ .speed = 0.5 }), fresh({ .speed = -1.0 }), both_ways);
  CHECK(from_forward.command.speed == 0.0);
  CHECK(from_forward.mode == GateMode::passing);
  CHECK(gate.step(passing({}), fresh({ .speed = -1.0 }), both_ways).command.speed == -1.0);
  CHECK(gate.step(passing({ .speed = -0.5 }), fresh({ .speed = 1.0 }), both_ways).command.speed == 0.0);
}

TEST_CASE("Command gate: the stop in reverse slows the vehicle on its curve to rest", "[command_gate][reverse]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  auto state = passing({ .speed = -1.5, .yaw_rate = 0.6 });
  int steps = 0;
  while (state.command.speed < 0.0 and steps < 100) {
    const double last_speed = state.command.speed;
    state = gate.step(state, { .command = { .speed = not_a_number }, .now = state.time + period }, both_ways);
    ++steps;
    CHECK(state.command.speed == last_speed + 0.125);
    CHECK(state.command.yaw_rate == Approx(-0.4 * state.command.speed).margin(1e-12));
  }

  CHECK(steps == 12);// 1.5 m/s at 2 m/s², in steps of 0.0625 s
  CHECK(state.mode == GateMode::stopping);
}

TEST_CASE("Command gate: in the stop in reverse, a slower command brakes harder, and one for forward stops at once",
  "[command_gate][reverse]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const auto last = stopping({ .speed = -1.0, .yaw_rate = 0.4 });

  CHECK(gate.step(last, fresh({ .speed = -1.5 }), both_ways).command.speed == -0.875);
  CHECK(gate.step(last, fresh({ .speed = -0.5 }), both_ways).command == GuidedCommand{ .speed = -0.5, .yaw_rate = 0.2 });
  CHECK(gate.step(last, fresh({ .speed = 1.0 }), both_ways).command.speed == 0.0);
}

TEST_CASE("Command gate: only speeds of the direction of travel pass", "[command_gate][reverse]")
{
  CommandGate gate{ both_ways };
  double time = 1.0;
  const auto pass = [&](double speed) {
    time += 0.05;
    gate.take({ .speed = speed }, time);
    return gate.update(time).value().speed;
  };

  CHECK(pass(1.0) == 1.0);
  CHECK(pass(0.0) == 0.0);
  CHECK(pass(-1.0) == 0.0);
  gate.set_travel_direction(control::TravelDirection::reverse);
  CHECK(pass(-1.0) == -1.0);
  CHECK(pass(0.0) == 0.0);
  CHECK(pass(1.0) == 0.0);
  CHECK_FALSE(gate.is_stopping());
  CHECK(gate.limits() == both_ways);
}

TEST_CASE("Command gate: a first command that is not valid leaves the vehicle at rest", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  const auto state = gate.step({}, fresh({ .speed = not_a_number, .yaw_rate = 1.0 }), limits);

  CHECK(state.command == GuidedCommand{});
  CHECK(state.mode == GateMode::stopping);
}

TEST_CASE("Command gate: limits that are not usable give no speed and no yaw rate at once", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  constexpr std::array members{ &CommandGateLimits::most_speed,
    &CommandGateLimits::most_reverse_speed,
    &CommandGateLimits::most_yaw_rate,
    &CommandGateLimits::most_yaw_acceleration,
    &CommandGateLimits::stop_deceleration,
    &CommandGateLimits::command_timeout,
    &CommandGateLimits::period };
  for (const auto member : members) {
    for (const double value : { not_a_number, infinity, -infinity, -1.0, 1.1e6 }) {
      auto bad = limits;
      bad.*member = value;
      CAPTURE(value);
      CHECK_FALSE(control::are_usable(bad));
      const auto state =
        gate.step(passing({ .speed = 3.0, .yaw_rate = 0.5 }), fresh({ .speed = 3.0, .yaw_rate = 0.5 }), bad);
      CHECK(state.command == GuidedCommand{});
      CHECK(state.mode == GateMode::stopping);
    }
  }
}

TEST_CASE("Command gate: a stop needs a deceleration, a timeout and a period above zero", "[command_gate]")
{
  for (const auto member :
    { &CommandGateLimits::stop_deceleration, &CommandGateLimits::command_timeout, &CommandGateLimits::period }) {
    auto bad = limits;
    bad.*member = 0.0;
    CHECK_FALSE(control::are_usable(bad));
  }
  CHECK(control::are_usable(limits));
}

TEST_CASE("Command gate: a state that is not usable gives no speed and no yaw rate at once", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const double bad = GENERATE(not_a_number, infinity, -infinity, 1.1e6, -1.1e6);
  for (const auto& last : { passing({ .speed = bad }), passing({ .yaw_rate = bad }), stopping({ .speed = bad }) }) {
    const auto state = gate.step(last, fresh({ .speed = 3.0 }), limits);
    CHECK(state.command == GuidedCommand{});
    CHECK(state.mode == GateMode::stopping);
  }
}

TEST_CASE("Command gate: a mode that does not exist counts as stopping", "[command_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  auto last = passing({ .speed = 2.0 });
  last.mode = static_cast<GateMode>(77);

  CHECK(gate.step(last, fresh({ .speed = 3.0 }), limits).mode == GateMode::stopping);
}

namespace {
class RandomGateValues
{
public:
  explicit RandomGateValues(std::uint32_t seed) : random_{ seed } {}

  auto chance(double share) -> bool { return std::bernoulli_distribution{ share }(random_); }
  auto between(double low, double high) -> double { return std::uniform_real_distribution<double>{ low, high }(random_); }

  // `usual`, or now and then any bits or a special value.
  auto or_strange(double usual, double share) -> double
  {
    if (not chance(share)) { return usual; }
    if (chance(0.5)) { return std::bit_cast<double>(random_()); }
    constexpr std::array special{ not_a_number, infinity, -infinity, 0.0, -0.0, Double::denorm_min(), Double::max(),
      Double::lowest(), 1.0e6, 1.0e12 };
    return special.at(std::uniform_int_distribution<std::size_t>{ 0, special.size() - 1 }(random_));
  }

  auto random_limits(double strange) -> CommandGateLimits
  {
    return { .most_speed = or_strange(between(0.0, 20.0), strange),
      .most_reverse_speed = or_strange(between(0.0, 20.0), strange),
      .most_yaw_rate = or_strange(between(0.0, 3.0), strange),
      .most_yaw_acceleration = or_strange(between(0.0, 30.0), strange),
      .stop_deceleration = or_strange(between(0.1, 6.0), strange),
      .command_timeout = or_strange(between(0.05, 0.5), strange),
      .period = or_strange(between(0.001, 0.2), strange) };
  }

private:
  std::mt19937_64 random_;
};

auto same_bits(const GateState& left, const GateState& right) -> bool
{
  // Zero can have either sign.
  return left == right and std::isfinite(left.command.speed) and std::isfinite(left.command.yaw_rate);
}
}// namespace

TEST_CASE("Command gate: the reference and the step in Ada agree on random sequences", "[command_gate]")
{
  int passed = 0;
  int stopped = 0;
  int released = 0;
  for (std::uint32_t seed = 0; seed < 5'000; ++seed) {
    RandomGateValues random{ seed };
    const double strange = seed % 2 == 0 ? 0.003 : 0.0;
    auto gate_limits = random.random_limits(seed % 10 == 0 ? 0.05 : 0.0);
    GateState state{};
    double time = random.between(0.0, 1000.0);
    for (int cycle = 0; cycle < 200; ++cycle) {
      time += random.between(0.001, 0.1);
      const GateInput input{ .command = { .speed = random.or_strange(random.between(-22.0, 22.0), strange),
                               .yaw_rate = random.or_strange(random.between(-4.0, 4.0), strange) },
        .command_time = random.or_strange(time - (random.chance(0.01) ? 0.6 : random.between(0.0, 0.05)), strange),
        .now = random.or_strange(time, strange),
        .release = random.chance(0.1) };
      if (random.chance(strange)) { state.command.speed = random.or_strange(state.command.speed, 1.0); }

      const auto reference = reference_gate_step(state, input, gate_limits);
      const auto assured = control::gate_step(state, input, gate_limits);

      if (not same_bits(reference, assured)) {
        CAPTURE(seed, cycle, reference.command.speed, assured.command.speed, reference.command.yaw_rate,
          assured.command.yaw_rate, reference.time, assured.time, reference.mode, assured.mode);
        FAIL("the two steps differ");
      }
      passed += assured.mode == GateMode::passing ? 1 : 0;
      stopped += assured.mode == GateMode::stopping ? 1 : 0;
      released += state.mode == GateMode::stopping and assured.mode == GateMode::passing ? 1 : 0;
      state = assured;
    }
  }
  CHECK(passed > 10'000);
  CHECK(stopped > 10'000);
  CHECK(released > 1'000);
}

TEST_CASE("Command gate: the reference and the step in Ada agree on any bits", "[command_gate]")
{
  std::mt19937_64 random{ 1 };
  const auto any = [&] { return std::bit_cast<double>(random()); };
  int differences = 0;
  for (int i = 0; i < 200'000; ++i) {
    const GateState last{ .command = { .speed = any(), .yaw_rate = any() },
      .time = any(),
      .mode = static_cast<GateMode>(random() % 4) };
    const GateInput input{ .command = { .speed = any(), .yaw_rate = any() },
      .command_time = any(),
      .now = any(),
      .release = random() % 2 == 0 };
    auto any_limits = limits;
    if (i % 4 == 0) { any_limits.most_speed = any(); }
    if (i % 4 == 2) { any_limits.most_reverse_speed = any(); }
    if (i % 4 == 1) { any_limits.most_yaw_acceleration = any(); }
    differences +=
      same_bits(reference_gate_step(last, input, any_limits), control::gate_step(last, input, any_limits))
        ? 0
        : 1;
  }
  CHECK(differences == 0);
}

TEST_CASE("Command gate: it gives nothing before the first command", "[command_gate]")
{
  CommandGate gate{ limits };

  CHECK_FALSE(gate.update(1.0).has_value());
  gate.take({ .speed = 2.0 }, 1.0);
  CHECK(gate.update(1.05) == GuidedCommand{ .speed = 2.0 });
}

TEST_CASE("Command gate: when the controller gives no new command, the vehicle stops and waits for the release",
  "[command_gate]")
{
  CommandGate gate{ limits };
  gate.take({ .speed = 2.0 }, 1.0);
  double time = 1.0;
  const auto run = [&](int cycles, bool controller_works) {
    GuidedCommand command;
    for (int i = 0; i < cycles; ++i) {
      time += 0.05;
      if (controller_works) { gate.take({ .speed = 2.0 }, time); }
      command = gate.update(time).value();
    }
    return command;
  };

  CHECK(run(5, false).speed == 2.0);
  CHECK_FALSE(gate.is_stopping());
  CHECK(run(30, false).speed == 0.0);
  CHECK(gate.is_stopping());
  CHECK(run(20, true).speed == 0.0);
  gate.release();
  CHECK(run(1, true).speed == 2.0);
  CHECK_FALSE(gate.is_stopping());
}

TEST_CASE("Command gate: a release while the vehicle still stops has no later effect", "[command_gate]")
{
  CommandGate gate{ limits };
  gate.take({ .speed = 2.0 }, 1.0);
  REQUIRE(gate.update(1.0).has_value());
  gate.take({ .speed = not_a_number }, 1.05);
  REQUIRE(gate.update(1.05).has_value());
  gate.release();

  std::optional<GuidedCommand> command;
  for (int i = 1; i <= 40; ++i) {
    const double time = 1.05 + 0.05 * i;
    gate.take({ .speed = 2.0 }, time);
    command = gate.update(time);
  }

  CHECK(command == GuidedCommand{});
  CHECK(gate.is_stopping());
}

TEST_CASE("Command gate: a reset waits for a first command again", "[command_gate]")
{
  CommandGate gate{ limits };
  gate.take({ .speed = not_a_number }, 1.0);
  REQUIRE(gate.update(1.0).has_value());

  gate.reset();

  CHECK_FALSE(gate.is_stopping());
  CHECK_FALSE(gate.update(0.5).has_value());
}

TEST_CASE("Command gate: it refuses limits that are not usable", "[command_gate]")
{
  auto bad = limits;
  bad.most_speed = not_a_number;

  CHECK_THROWS_AS(CommandGate{ bad }, std::invalid_argument);
  CommandGate gate{ limits };
  CHECK_THROWS_AS(gate.set_limits(bad), std::invalid_argument);
  CHECK(gate.limits() == limits);
}
