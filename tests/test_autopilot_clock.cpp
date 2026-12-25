#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>

#include "mavlink_link/autopilot_clock.hpp"

using Catch::Approx;
using mavlink_link::AutopilotClock;

namespace {
auto nanoseconds(double time) -> std::int64_t { return std::llround(time * 1e9); }

// One exchange: the companion asks at `sent`, the autopilot answers with `autopilot_time`, and the answer arrives at
// `received`.
void exchange(AutopilotClock& clock, double sent, double autopilot_time, double received)
{
  const auto request = clock.request(sent);
  clock.receive({ .answered_ns = nanoseconds(autopilot_time), .asked_ns = request.asked_ns }, received);
}
}// namespace

TEST_CASE("The clock of the autopilot has no local time before the first answer")
{
  AutopilotClock clock;
  CHECK(clock.request_due(0.0));
  clock.request(0.0);
  CHECK_FALSE(clock.local_time(18.0).has_value());
}

TEST_CASE("An answer to a time request gives the offset of the clock of the autopilot, to half the round trip")
{
  AutopilotClock clock;
  exchange(clock, 1.0, 19.01, 1.02);

  REQUIRE(clock.local_time(20.0).has_value());
  CHECK(*clock.local_time(20.0) == Approx(2.0).margin(1e-9));
  CHECK(clock.uncertainty(1.02) == Approx(0.01).margin(1e-9));
}

TEST_CASE("A slow round trip does not replace the offset from a quick one")
{
  AutopilotClock clock;
  exchange(clock, 1.0, 19.001, 1.002);
  // The answer waits 0.2 s on its way back, so the middle of the round trip is 0.1 s off.
  exchange(clock, 2.0, 20.001, 2.202);

  CHECK(*clock.local_time(21.0) == Approx(3.0).margin(1e-6));
}

TEST_CASE("The clock follows an autopilot that runs 50 ppm fast for an hour")
{
  AutopilotClock clock;
  const auto autopilot_time = [](double time) { return 18.0 + time * (1.0 + 50e-6); };
  for (double time = 0.0; time < 3600.0; time += 1.0) { exchange(clock, time, autopilot_time(time + 0.002), time + 0.004); }

  CHECK(*clock.local_time(autopilot_time(3600.0)) == Approx(3600.0).margin(1e-3));
}

TEST_CASE("The clock starts again when the autopilot restarts")
{
  AutopilotClock clock;
  exchange(clock, 100.0, 500.001, 100.002);
  exchange(clock, 101.0, 0.501, 101.002);

  CHECK(*clock.local_time(1.5) == Approx(102.0).margin(1e-6));
}

TEST_CASE("The clock ignores the time request of another system and an answer that it did not ask for")
{
  AutopilotClock clock;
  clock.request(1.0);
  clock.receive({ .answered_ns = 0, .asked_ns = nanoseconds(1.0) }, 1.01);
  clock.receive({ .answered_ns = nanoseconds(19.0), .asked_ns = nanoseconds(0.7) }, 1.01);

  CHECK_FALSE(clock.local_time(19.0).has_value());
}

TEST_CASE("An answer counts that arrives after the next request")
{
  AutopilotClock clock;
  const auto first = clock.request(1.0);
  clock.request(1.05);
  clock.receive({ .answered_ns = nanoseconds(19.03), .asked_ns = first.asked_ns }, 1.06);

  REQUIRE(clock.local_time(19.03).has_value());
  CHECK(*clock.local_time(19.03) == Approx(1.03).margin(1e-9));
}

TEST_CASE("The clock asks at each chance until it has an answer, and then once a second")
{
  AutopilotClock clock;
  clock.request(0.0);
  CHECK(clock.request_due(0.05));
  exchange(clock, 0.05, 18.05, 0.05);
  CHECK_FALSE(clock.request_due(0.5));
  CHECK(clock.request_due(1.05));
}
