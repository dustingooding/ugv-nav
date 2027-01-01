#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>

#include "control/direct_gate.hpp"
#include "direct_gate_reference.hpp"

using Catch::Approx;
using control::ControlInput;
using control::DirectGate;
using control::DirectGateInput;
using control::DirectGateLimits;
using control::DirectGateState;
using control::DriveCommand;
using control::EstimateStatus;
using control::GateMode;
using control::SpeedEstimate;

namespace {
using Double = std::numeric_limits<double>;
constexpr double not_a_number{ Double::quiet_NaN() };
constexpr double infinity{ Double::infinity() };

constexpr DirectGateLimits limits{ .most_drive = 3.0,
  .most_braking = 7.0,
  .most_turn = 0.5,
  .most_turn_rate = 1.0,
  .stop_deceleration = 2.0,
  .speed_allowance = 0.25,
  .speed_gain = 2.0,
  .rest_speed = 0.125,
  .timeout = 0.3,
  .period = 0.05 };

constexpr double now{ 100.0 };
constexpr double period{ 0.0625 };// exact in binary, so that the expected values are exact
constexpr ControlInput bad_command{ .acceleration = not_a_number };

struct Step
{
  const char* name;
  auto (*step)(const DirectGateState&, const DirectGateInput&, const DirectGateLimits&) -> DirectGateState;
};

// Each contract test runs on the reference and on the proven step.
auto each_step() -> Step
{
  return GENERATE(Step{ "reference", reference_direct_gate_step }, Step{ "Ada", control::direct_gate_step });
}

auto passing(ControlInput command, double speed) -> DirectGateState
{
  return { .command = command, .planned_speed = speed, .time = now - period, .mode = GateMode::passing };
}

auto stopping(double planned_speed, double least_braking = limits.stop_deceleration, double turn = 0.0)
  -> DirectGateState
{
  return { .command = { .acceleration = -least_braking, .turn = turn },
    .planned_speed = planned_speed,
    .least_braking = least_braking,
    .time = now - period,
    .mode = GateMode::stopping };
}

auto known(double speed) -> SpeedEstimate
{
  return { .value = speed, .valid_at = now, .status = EstimateStatus::aligned };
}

auto fresh(ControlInput command, SpeedEstimate speed = {}) -> DirectGateInput
{
  return { .command = command, .command_time = now, .speed = speed, .now = now };
}
}// namespace

TEST_CASE("Direct gate: a valid command within the limits passes unchanged, and the measured speed is kept",
  "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const ControlInput command{ .acceleration = -6.3, .turn = 0.13 };

  const auto state =
    gate.step(passing({ .acceleration = 2.0, .turn = 0.1 }, 4.0), fresh(command, known(5.0)), limits);

  CHECK(state.command.acceleration == command.acceleration);
  CHECK(state.command.turn == command.turn);
  CHECK(state.planned_speed == 5.0);
  CHECK(state.mode == GateMode::passing);
}

TEST_CASE("Direct gate: a valid command outside the ranges becomes the nearest within them", "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  const auto first = gate.step({}, fresh({ .acceleration = Double::max(), .turn = -9.0 }), limits);
  CHECK(first.command.acceleration == 3.0);
  CHECK(first.command.turn == -0.5);
  CHECK(first.mode == GateMode::passing);
  CHECK(gate.step(passing({}, 1.0), fresh({ .acceleration = -8.0 }), limits).command.acceleration == -7.0);
}

TEST_CASE("Direct gate: the turn changes at most by the limit times the elapsed time", "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  CHECK(gate.step(passing({ .turn = 0.25 }, 1.0), fresh({ .turn = 0.5 }), limits).command.turn == 0.25 + period);
  CHECK(gate.step(passing({ .turn = 0.25 }, 1.0), fresh({ .turn = -0.5 }), limits).command.turn == 0.25 - period);
}

namespace {
// A step from 4 m/s with a command that is not valid.
void check_stop_starts(const Step& gate, const DirectGateInput& input)
{
  CAPTURE(gate.name, input.command.acceleration, input.command.turn, input.command_time);
  const auto state = gate.step(passing({ .acceleration = 1.0, .turn = 0.25 }, 4.0), input, limits);

  CHECK(state.mode == GateMode::stopping);
  CHECK(state.planned_speed == 3.875);
  CHECK(state.command.acceleration == -2.0);
  CHECK(state.command.turn == 0.25 - period);
}
}// namespace

TEST_CASE("Direct gate: a command that is not finite starts the stop at the last known speed", "[direct_gate]")
{
  const auto gate = each_step();
  const double bad = GENERATE(not_a_number, infinity, -infinity);

  check_stop_starts(gate, fresh({ .acceleration = bad, .turn = 0.25 }));
  check_stop_starts(gate, fresh({ .acceleration = 1.0, .turn = bad }));
}

TEST_CASE("Direct gate: a command that is too old, from the future or without a time starts the stop", "[direct_gate]")
{
  const auto gate = each_step();
  auto input = fresh({ .acceleration = 1.0, .turn = 0.25 });
  input.command_time = GENERATE(now - 0.31, now + 0.001, not_a_number, -infinity);

  check_stop_starts(gate, input);
}

TEST_CASE("Direct gate: a clock that does not move forward starts the stop, which goes on by the stated period",
  "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  auto input = fresh({ .acceleration = 1.0 });
  input.now = GENERATE(now - period, now - 1.0, not_a_number, infinity);
  input.command_time = input.now;

  const auto state = gate.step(passing({ .acceleration = 1.0 }, 4.0), input, limits);

  CHECK(state.mode == GateMode::stopping);
  CHECK(state.planned_speed == Approx(3.9));
  CHECK(std::isfinite(state.time));
}

TEST_CASE("Direct gate: a stop that starts while the vehicle brakes harder keeps that braking", "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  const auto first = gate.step(passing({ .acceleration = -6.0 }, 4.0), fresh(bad_command), limits);
  CHECK(first.command.acceleration == -6.0);
  auto input = fresh(bad_command);
  input.now = now + period;
  CHECK(gate.step(first, input, limits).command.acceleration == -6.0);
}

TEST_CASE("Direct gate: a measured speed above the plan brakes harder, up to the full brakes", "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const auto braking_at = [&](double speed) {
    return -gate.step(stopping(4.0), fresh(bad_command, known(speed)), limits).command.acceleration;
  };

  CHECK(braking_at(3.875 + 0.25) == 2.0);// within the allowance
  CHECK(braking_at(3.875 + 0.25 + 1.0) == 4.0);
  CHECK(braking_at(-(3.875 + 0.25 + 1.0)) == 4.0);// it rolls backward
  CHECK(braking_at(50.0) == 7.0);
}

TEST_CASE("Direct gate: a measured speed below the plan, also a wrong zero, changes nothing", "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const auto blind = gate.step(stopping(4.0), fresh(bad_command), limits);

  CHECK(gate.step(stopping(4.0), fresh(bad_command, known(0.0)), limits) == blind);
  CHECK(gate.step(stopping(4.0), fresh(bad_command, known(2.0)), limits) == blind);
}

TEST_CASE("Direct gate: a speed that is not usable does not count", "[direct_gate]")
{
  const auto gate = each_step();
  constexpr auto aligned = EstimateStatus::aligned;
  const auto speed = GENERATE(SpeedEstimate{ 6.0, now, EstimateStatus::invalid },
    SpeedEstimate{ 6.0, now, static_cast<EstimateStatus>(77) },
    SpeedEstimate{ not_a_number, now, aligned },
    SpeedEstimate{ infinity, now, aligned },
    SpeedEstimate{ 1.0e7, now, aligned },
    SpeedEstimate{ 6.0, now - 0.31, aligned },
    SpeedEstimate{ 6.0, now + 0.001, aligned },
    SpeedEstimate{ 6.0, not_a_number, aligned });
  CAPTURE(gate.name, speed.value, speed.valid_at, speed.status);

  CHECK(gate.step(stopping(4.0), fresh(bad_command, speed), limits).command.acceleration == -2.0);
  CHECK(gate.step(passing({}, 4.0), fresh({}, speed), limits).planned_speed == 4.0);
}

TEST_CASE("Direct gate: without a usable speed, a drive raises the speed at which a stop starts, and braking keeps it",
  "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  CHECK(gate.step(passing({}, 4.0), fresh({ .acceleration = 2.0 }), limits).planned_speed == 4.125);
  CHECK(gate.step(passing({}, 4.0), fresh({ .acceleration = -2.0 }), limits).planned_speed == 4.0);
}

TEST_CASE("Direct gate: the stop straightens the wheels, and the full brakes hold the vehicle after its plan",
  "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  auto state = passing({ .acceleration = 1.0, .turn = -0.4 }, 3.0);
  int steps = 0;
  while ((state.mode == GateMode::passing or state.planned_speed > 0.0) and steps < 100) {
    const double turn_before = state.command.turn;
    state = gate.step(state, { .command = bad_command, .now = state.time + period }, limits);
    ++steps;
    CHECK(std::abs(state.command.turn) <= std::abs(turn_before));
    if (state.planned_speed > 0.0) { CHECK(state.command.acceleration == -2.0); }
  }

  CHECK(steps == 24);// 3 m/s at 2 m/s², in steps of 0.0625 s
  CHECK(state.command.acceleration == -7.0);
  CHECK(state.command.turn == 0.0);
}

TEST_CASE("Direct gate: in the stop, a valid command can only brake harder", "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  CHECK(gate.step(stopping(4.0), fresh({ .acceleration = 3.0, .turn = 0.5 }), limits).command.acceleration == -2.0);
  const auto harder = gate.step(stopping(4.0), fresh({ .acceleration = -5.0, .turn = 0.5 }), limits);
  CHECK(harder.command.acceleration == -5.0);
  CHECK(harder.command.turn == 0.0);
  CHECK(harder.mode == GateMode::stopping);
  CHECK(gate.step(stopping(4.0), fresh({ .acceleration = -50.0 }), limits).command.acceleration == -7.0);
}

TEST_CASE("Direct gate: only a release of a vehicle that stands, with a valid command, ends the stop", "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const auto mode_after = [&](const DirectGateState& last, DirectGateInput input) {
    input.release = true;
    return gate.step(last, input, limits).mode;
  };
  const ControlInput command{ .acceleration = 1.0 };

  CHECK(gate.step(stopping(0.0), fresh(command, known(0.0)), limits).mode == GateMode::stopping);
  CHECK(mode_after(stopping(0.0), fresh(command, known(0.1))) == GateMode::passing);
  CHECK(mode_after(stopping(0.0), fresh(command, known(0.2))) == GateMode::stopping);
  CHECK(mode_after(stopping(0.0), fresh(command)) == GateMode::stopping);
  CHECK(mode_after(stopping(2.0), fresh(command, known(0.0))) == GateMode::stopping);
  CHECK(mode_after(stopping(0.0), fresh(bad_command, known(0.0))) == GateMode::stopping);
}

TEST_CASE("Direct gate: a first command that is not valid gives the full brakes", "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);

  const auto state = gate.step({}, fresh(bad_command), limits);

  CHECK(state.command.acceleration == -7.0);
  CHECK(state.command.turn == 0.0);
  CHECK(state.mode == GateMode::stopping);
}

TEST_CASE("Direct gate: limits that are not usable give the fallback braking at once", "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  constexpr std::array members{ &DirectGateLimits::most_drive,
    &DirectGateLimits::most_braking,
    &DirectGateLimits::most_turn,
    &DirectGateLimits::most_turn_rate,
    &DirectGateLimits::stop_deceleration,
    &DirectGateLimits::speed_allowance,
    &DirectGateLimits::speed_gain,
    &DirectGateLimits::rest_speed,
    &DirectGateLimits::timeout,
    &DirectGateLimits::period };
  for (const auto member : members) {
    for (const double value : { not_a_number, infinity, -infinity, -1.0, 1.1e6 }) {
      auto bad = limits;
      bad.*member = value;
      CAPTURE(value);
      CHECK_FALSE(control::are_usable(bad));
      const auto state = gate.step(passing({ .turn = 0.3 }, 3.0), fresh({ .acceleration = 1.0 }), bad);
      CHECK(state.command.acceleration == -5.0);
      CHECK(state.command.turn == 0.0);
      CHECK(state.mode == GateMode::stopping);
    }
  }
}

TEST_CASE("Direct gate: a stop needs brakes, a turn rate, a deceleration, a timeout and a period above zero",
  "[direct_gate]")
{
  for (const auto member : { &DirectGateLimits::most_braking,
         &DirectGateLimits::most_turn_rate,
         &DirectGateLimits::stop_deceleration,
         &DirectGateLimits::timeout,
         &DirectGateLimits::period }) {
    auto bad = limits;
    bad.*member = 0.0;
    CHECK_FALSE(control::are_usable(bad));
  }
  CHECK(control::are_usable(limits));
}

TEST_CASE("Direct gate: a state that is not usable gives the full brakes at once", "[direct_gate]")
{
  const auto gate = each_step();
  CAPTURE(gate.name);
  const double bad = GENERATE(not_a_number, infinity, -infinity, 1.1e6, -1.1e6);
  for (const auto& last :
    { passing({ .acceleration = bad }, 1.0), passing({ .turn = bad }, 1.0), passing({}, bad), stopping(1.0, bad) }) {
    const auto state = gate.step(last, fresh({ .acceleration = 1.0 }), limits);
    CHECK(state.command.acceleration == -7.0);
    CHECK(state.command.turn == 0.0);
    CHECK(state.mode == GateMode::stopping);
  }
}

namespace {
class RandomValues
{
public:
  explicit RandomValues(std::uint32_t seed) : random_{ seed } {}

  auto chance(double share) -> bool { return std::bernoulli_distribution{ share }(random_); }
  auto between(double low, double high) -> double { return std::uniform_real_distribution<double>{ low, high }(random_); }
  auto any() -> double { return std::bit_cast<double>(random_()); }
  auto status() -> EstimateStatus { return static_cast<EstimateStatus>(random_() % 5); }

  // `usual`, or now and then any bits or a special value.
  auto or_strange(double usual, double share) -> double
  {
    if (not chance(share)) { return usual; }
    if (chance(0.5)) { return any(); }
    constexpr std::array special{ not_a_number, infinity, -infinity, 0.0, -0.0, Double::denorm_min(), Double::max(),
      Double::lowest(), 1.0e6, 1.0e12 };
    return special.at(std::uniform_int_distribution<std::size_t>{ 0, special.size() - 1 }(random_));
  }

  auto limits(double strange) -> DirectGateLimits
  {
    return { .most_drive = or_strange(between(0.0, 6.0), strange),
      .most_braking = or_strange(between(1.0, 8.0), strange),
      .most_turn = or_strange(between(0.0, 0.8), strange),
      .most_turn_rate = or_strange(between(0.1, 8.0), strange),
      .stop_deceleration = or_strange(between(0.5, 4.0), strange),
      .speed_allowance = or_strange(between(0.0, 1.0), strange),
      .speed_gain = or_strange(between(0.0, 5.0), strange),
      .rest_speed = or_strange(between(0.0, 0.5), strange),
      .timeout = or_strange(between(0.05, 0.5), strange),
      .period = or_strange(between(0.001, 0.2), strange) };
  }

private:
  std::mt19937_64 random_;
};

// Zero can have either sign.
auto agree(const DirectGateState& left, const DirectGateState& right) -> bool
{
  return left == right and std::isfinite(left.command.acceleration) and std::isfinite(left.command.turn);
}
}// namespace

TEST_CASE("Direct gate: the reference and the step in Ada agree on random sequences", "[direct_gate]")
{
  int passed = 0;
  int stopped = 0;
  int released = 0;
  for (std::uint32_t seed = 0; seed < 5'000; ++seed) {
    RandomValues random{ seed };
    const double strange = seed % 2 == 0 ? 0.003 : 0.0;
    const auto gate_limits = random.limits(seed % 10 == 0 ? 0.05 : 0.0);
    DirectGateState state{};
    double time = random.between(0.0, 1000.0);
    double speed = random.between(0.0, 3.0);
    for (int cycle = 0; cycle < 200; ++cycle) {
      const double step = random.between(0.001, 0.1);
      time += step;
      speed = std::max(0.0, speed + state.command.acceleration * step);
      if (not(speed < 30.0)) { speed = 0.0; }
      const DirectGateInput input{
        .command = { .acceleration = random.or_strange(random.between(-9.0, 7.0), strange),
          .turn = random.or_strange(random.between(-1.0, 1.0), strange) },
        .command_time = random.or_strange(time - (random.chance(0.01) ? 0.6 : random.between(0.0, 0.05)), strange),
        .speed = { .value = random.or_strange(speed, strange),
          .valid_at = random.or_strange(time - (random.chance(0.05) ? 0.6 : random.between(0.0, 0.05)), strange),
          .status = random.chance(0.05) ? random.status() : EstimateStatus::aligned },
        .now = random.or_strange(time, strange),
        .release = random.chance(0.1)
      };
      if (random.chance(strange)) { state.planned_speed = random.or_strange(state.planned_speed, 1.0); }

      const auto reference = reference_direct_gate_step(state, input, gate_limits);
      const auto assured = control::direct_gate_step(state, input, gate_limits);

      if (not agree(reference, assured)) {
        CAPTURE(seed, cycle, reference.command.acceleration, assured.command.acceleration, reference.command.turn,
          assured.command.turn, reference.planned_speed, assured.planned_speed, reference.least_braking,
          assured.least_braking, reference.time, assured.time, reference.mode, assured.mode);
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

TEST_CASE("Direct gate: the reference and the step in Ada agree on any bits", "[direct_gate]")
{
  RandomValues random{ 1 };
  int differences = 0;
  for (int i = 0; i < 200'000; ++i) {
    const DirectGateState last{ .command = { .acceleration = random.any(), .turn = random.any() },
      .planned_speed = random.any(),
      .least_braking = random.any(),
      .time = random.any(),
      .mode = static_cast<GateMode>(random.status()) };
    const DirectGateInput input{ .command = { .acceleration = random.any(), .turn = random.any() },
      .command_time = random.any(),
      .speed = { .value = random.any(), .valid_at = random.any(), .status = random.status() },
      .now = random.any(),
      .release = random.chance(0.5) };
    auto any_limits = limits;
    if (i % 4 == 0) { any_limits.most_braking = random.any(); }
    if (i % 4 == 1) { any_limits.speed_gain = random.any(); }
    differences += agree(reference_direct_gate_step(last, input, any_limits),
                     control::direct_gate_step(last, input, any_limits))
                     ? 0
                     : 1;
  }
  CHECK(differences == 0);
}

TEST_CASE("Direct gate: when the controller gives no new command, it stops and waits for the release", "[direct_gate]")
{
  DirectGate gate{ limits };
  CHECK_FALSE(gate.update(0.95).has_value());
  double time = 1.0;
  const auto run = [&](int cycles, bool controller_works, double speed) {
    DriveCommand command;
    for (int i = 0; i < cycles; ++i) {
      time += 0.05;
      if (controller_works) { gate.take(DriveCommand{ .acceleration = 1.0 }, time); }
      gate.take({ .value = speed, .valid_at = time, .status = EstimateStatus::aligned });
      command = gate.update(time).value();
    }
    return command.acceleration;
  };

  CHECK(run(2, true, 1.0) == 1.0);
  CHECK(run(5, false, 1.0) == 1.0);
  CHECK_FALSE(gate.is_stopping());
  CHECK(run(3, false, 0.8) == -2.0);
  CHECK(gate.is_stopping());
  gate.release();
  CHECK(run(20, false, 0.0) == -7.0);
  CHECK(run(5, true, 0.0) == -7.0);// the release came while it stopped, and has no later effect
  gate.release();
  CHECK(run(1, true, 0.0) == 1.0);
  CHECK_FALSE(gate.is_stopping());
}

TEST_CASE("Direct gate: a reset waits for a first command again", "[direct_gate]")
{
  DirectGate gate{ limits };
  gate.take(DriveCommand{ .acceleration = not_a_number }, 1.0);
  REQUIRE(gate.update(1.0).has_value());

  gate.reset();

  CHECK_FALSE(gate.is_stopping());
  CHECK_FALSE(gate.update(0.5).has_value());
}

TEST_CASE("Direct gate: it refuses limits that are not usable", "[direct_gate]")
{
  auto bad = limits;
  bad.most_braking = not_a_number;

  CHECK_THROWS_AS(DirectGate{ bad }, std::invalid_argument);
  DirectGate gate{ limits };
  CHECK_THROWS_AS(gate.set_limits(bad), std::invalid_argument);
  CHECK(gate.limits() == limits);
}

TEST_CASE("Direct gate: a command keeps its gear, also while the gate stops the vehicle", "[direct_gate][reverse]")
{
  DirectGate gate{ limits };
  gate.take({ .acceleration = 1.0, .turn = 0.0, .direction = control::TravelDirection::reverse }, 1.0);

  CHECK(gate.update(1.0).value().direction == control::TravelDirection::reverse);
  const auto late = gate.update(5.0).value();
  REQUIRE(gate.is_stopping());
  CHECK(late.direction == control::TravelDirection::reverse);
}

TEST_CASE("Direct gate: a stop in reverse gear brakes as a stop in forward gear at the same speed", "[direct_gate][reverse]")
{
  const auto braking_while = [](control::TravelDirection gear, double speed) {
    DirectGate gate{ limits };
    gate.take({ .acceleration = -1.0, .turn = 0.0, .direction = gear }, 1.0);
    gate.take({ .value = speed, .valid_at = 1.0, .status = EstimateStatus::aligned });
    REQUIRE(gate.update(1.0).has_value());
    gate.take({ .acceleration = not_a_number, .turn = 0.0, .direction = gear }, 1.05);
    gate.take({ .value = speed, .valid_at = 1.05, .status = EstimateStatus::aligned });
    return gate.update(1.05).value().acceleration;
  };

  const auto backing_up = braking_while(control::TravelDirection::reverse, -1.5);
  CHECK(backing_up == -limits.stop_deceleration);
  CHECK(backing_up == braking_while(control::TravelDirection::forward, 1.5));
}
