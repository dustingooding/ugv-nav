#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <random>

#include "estimation/clock_mapping.hpp"

using Catch::Approx;

namespace {

constexpr double least_latency{ 0.05 };
constexpr double sample_period{ 0.1 };

// A source clock with an offset and a rate error, whose samples arrive with a half-normal jitter over the least latency.
struct Source
{
  double offset{};
  double rate_error{};
  double jitter{};
  std::mt19937 random{ 3 };

  [[nodiscard]] auto stamp(double time) const -> double { return offset + (1.0 + rate_error) * time; }
  auto arrival(double time) -> double
  {
    return time + least_latency + jitter * std::abs(std::normal_distribution<double>{ 0.0, 1.0 }(random));
  }
};

auto mapping() -> estimation::ClockMapping { return estimation::ClockMapping{ { .least_latency = least_latency } }; }

// Sends the samples from `start` to `end`, and gives the largest error of the local time of a sample after `settled`.
auto largest_error(estimation::ClockMapping& clock, Source& source, double start, double end, double settled) -> double
{
  double largest = 0.0;
  const int samples = static_cast<int>(std::lround((end - start) / sample_period));
  for (int sample = 0; sample < samples; ++sample) {
    const double time = start + sample * sample_period;
    clock.observe(source.stamp(time), source.arrival(time));
    if (time >= settled) { largest = std::max(largest, std::abs(clock.local_time(source.stamp(time)).value() - time)); }
  }
  return largest;
}

}// namespace

TEST_CASE("Clock mapping: it gives no local time before the first sample", "[clock_mapping]")
{
  CHECK_FALSE(mapping().local_time(1.0).has_value());
}

TEST_CASE("Clock mapping: the first sample gives the offset of the source clock", "[clock_mapping]")
{
  auto clock = mapping();

  clock.observe(18.0, 2.05);

  CHECK(clock.local_time(18.0).value() == Approx(2.0));
  CHECK(clock.local_time(18.3).value() == Approx(2.3));
}

TEST_CASE("Clock mapping: the jitter of the arrivals does not move the local time", "[clock_mapping]")
{
  auto clock = mapping();
  Source source{ .offset = 18.0, .jitter = 0.01 };

  CHECK(largest_error(clock, source, 0.0, 120.0, 5.0) < 0.002);
}

TEST_CASE("Clock mapping: it follows a source clock that runs fast", "[clock_mapping]")
{
  auto clock = mapping();
  Source source{ .offset = 18.0, .rate_error = 50e-6, .jitter = 0.01 };

  CHECK(largest_error(clock, source, 0.0, 1800.0, 5.0) < 0.002);
}

TEST_CASE("Clock mapping: it follows a source clock that runs slow", "[clock_mapping]")
{
  auto clock = mapping();
  Source source{ .offset = 18.0, .rate_error = -50e-6, .jitter = 0.01 };

  CHECK(largest_error(clock, source, 0.0, 1800.0, 5.0) < 0.002);
}

TEST_CASE("Clock mapping: one very late sample does not move the local time", "[clock_mapping]")
{
  auto clock = mapping();
  Source source{ .offset = 18.0 };
  largest_error(clock, source, 0.0, 5.0, 0.0);

  clock.observe(source.stamp(5.0), 5.0 + least_latency + 2.0);

  CHECK(clock.local_time(source.stamp(5.0)).value() == Approx(5.0).margin(0.001));
}

TEST_CASE("Clock mapping: it starts again when the source clock steps back", "[clock_mapping]")
{
  // A device that starts again counts its time from zero.
  auto clock = mapping();
  Source before{ .offset = 100.0 };
  largest_error(clock, before, 0.0, 10.0, 0.0);
  Source after{ .offset = -10.0 };

  CHECK(largest_error(clock, after, 10.0, 20.0, 10.5) < 0.002);
}

TEST_CASE("Clock mapping: it follows a source clock that steps forward at once", "[clock_mapping]")
{
  auto clock = mapping();
  Source before{ .offset = 0.0 };
  largest_error(clock, before, 0.0, 10.0, 0.0);
  Source after{ .offset = 100.0 };

  CHECK(largest_error(clock, after, 10.0, 20.0, 10.0) < 0.002);
}

TEST_CASE("Clock mapping: it recovers from one stamp that is far ahead", "[clock_mapping]")
{
  auto clock = mapping();
  Source source{ .offset = 18.0 };
  largest_error(clock, source, 0.0, 5.0, 0.0);
  clock.observe(source.stamp(5.0) + 60.0, 5.0 + least_latency);

  CHECK(largest_error(clock, source, 5.1, 10.0, 5.6) < 0.002);
}

TEST_CASE("Clock mapping: a reset forgets the source clock", "[clock_mapping]")
{
  auto clock = mapping();
  clock.observe(18.0, 2.05);

  clock.reset();

  CHECK_FALSE(clock.local_time(18.0).has_value());
}
