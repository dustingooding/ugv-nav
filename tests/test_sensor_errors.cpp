#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <vector>

#include "sim/sensor_errors.hpp"

using Catch::Approx;

namespace {
// The standard deviation of the values about zero.
auto root_mean_square(const std::vector<double>& values) -> double
{
  double sum = 0.0;
  for (const double value : values) { sum += value * value; }
  return std::sqrt(sum / static_cast<double>(values.size()));
}

// The error of `samples` readings of a zero truth, `dt` apart.
auto errors_of(const sim::ErrorModel& model, std::uint32_t seed, int samples, double dt) -> std::vector<double>
{
  sim::ErrorProcess process{ model, seed };
  std::vector<double> errors;
  for (int i = 0; i < samples; ++i) { errors.push_back(process.read(0.0, dt)); }
  return errors;
}

// The error after `duration` of a zero truth, for each of `seeds` processes.
auto final_errors(const sim::ErrorModel& model, int seeds, double duration, double dt) -> std::vector<double>
{
  std::vector<double> errors;
  const int steps = static_cast<int>(std::round(duration / dt));
  for (int seed = 1; seed <= seeds; ++seed) {
    errors.push_back(errors_of(model, static_cast<std::uint32_t>(seed), steps, dt).back());
  }
  return errors;
}
}// namespace

TEST_CASE("Sensor errors: a model with no error reads the truth exactly", "[sensor_errors]")
{
  sim::ErrorProcess process{ {}, 1 };

  CHECK(process.read(1.2345678, 0.01) == 1.2345678);
  CHECK(process.read(-7.5, 0.01) == -7.5);
}

TEST_CASE("Sensor errors: white noise has its standard deviation and no memory", "[sensor_errors]")
{
  const auto errors = errors_of({ .white = 0.3 }, 5, 50000, 0.01);

  CHECK(root_mean_square(errors) == Approx(0.3).epsilon(0.02));
  double correlation = 0.0;
  for (std::size_t i = 1; i < errors.size(); ++i) { correlation += errors[i] * errors[i - 1]; }
  correlation /= static_cast<double>(errors.size() - 1) * 0.09;
  CHECK(std::abs(correlation) < 0.02);
}

TEST_CASE("Sensor errors: a turn-on bias stays the same in one run and has its standard deviation over runs",
  "[sensor_errors]")
{
  const auto run = errors_of({ .bias = 0.5 }, 9, 100, 0.01);
  CHECK(run.front() == run.back());

  CHECK(root_mean_square(final_errors({ .bias = 0.5 }, 4000, 0.01, 0.01)) == Approx(0.5).epsilon(0.05));
}

TEST_CASE("Sensor errors: a random walk grows with the square root of time", "[sensor_errors]")
{
  const sim::ErrorModel walk{ .random_walk = 0.2 };

  CHECK(root_mean_square(final_errors(walk, 2000, 1.0, 0.01)) == Approx(0.2).epsilon(0.06));
  CHECK(root_mean_square(final_errors(walk, 2000, 4.0, 0.01)) == Approx(0.4).epsilon(0.06));
}

TEST_CASE("Sensor errors: a Gauss-Markov error holds its standard deviation and forgets over its time constant",
  "[sensor_errors]")
{
  const sim::ErrorModel markov{ .markov_deviation = 0.4, .markov_time = 2.0 };
  constexpr double dt = 0.05;
  const auto errors = errors_of(markov, 3, 400000, dt);

  CHECK(root_mean_square(errors) == Approx(0.4).epsilon(0.05));
  const auto lag = static_cast<std::size_t>(2.0 / dt);
  double correlation = 0.0;
  for (std::size_t i = lag; i < errors.size(); ++i) { correlation += errors[i] * errors[i - lag]; }
  correlation /= static_cast<double>(errors.size() - lag) * 0.16;
  CHECK(correlation == Approx(std::exp(-1.0)).margin(0.06));
}

TEST_CASE("Sensor errors: a Gauss-Markov error starts at its steady state", "[sensor_errors]")
{
  const sim::ErrorModel markov{ .markov_deviation = 0.4, .markov_time = 100.0 };

  CHECK(root_mean_square(final_errors(markov, 4000, 0.01, 0.01)) == Approx(0.4).epsilon(0.05));
}

TEST_CASE("Sensor errors: a scale error multiplies the truth by the same factor in one run", "[sensor_errors]")
{
  sim::ErrorProcess process{ { .scale = 0.02 }, 4 };

  const double factor = process.read(10.0, 0.01) / 10.0;

  CHECK(factor != 1.0);
  CHECK(process.read(-5.0, 0.01) == Approx(-5.0 * factor));
}

TEST_CASE("Sensor errors: a reading is rounded to the resolution of the sensor", "[sensor_errors]")
{
  sim::ErrorProcess process{ { .resolution = 0.25 }, 1 };

  CHECK(process.read(1.1, 0.01) == 1.0);
  CHECK(process.read(1.2, 0.01) == 1.25);
  CHECK(process.read(-0.3, 0.01) == -0.25);
}

TEST_CASE("Sensor errors: the same seed gives the same errors", "[sensor_errors]")
{
  const sim::ErrorModel model{ .white = 0.1, .bias = 0.2, .random_walk = 0.05, .markov_deviation = 0.1, .markov_time = 1.0 };

  CHECK(errors_of(model, 21, 50, 0.01) == errors_of(model, 21, 50, 0.01));
  CHECK(errors_of(model, 21, 50, 0.01) != errors_of(model, 22, 50, 0.01));
}

TEST_CASE("Sensor clock: a stamp has the offset, the rate error and the resolution of the clock", "[sensor_errors]")
{
  const sim::SourceClock clock{ { .offset = 18.0, .rate_error_ppm = 50.0, .resolution = 0.001 } };

  CHECK(clock.stamp(0.0) == Approx(18.0));
  CHECK(clock.stamp(1000.0) == Approx(18.0 + 1000.0 * (1.0 + 50e-6)).margin(1e-9));
  CHECK(clock.stamp(1.23456) == Approx(19.234).margin(1e-9));
}

TEST_CASE("Sensor clock: an ideal clock gives the true time", "[sensor_errors]")
{
  const sim::SourceClock clock{ {} };

  CHECK(clock.stamp(3.14159) == 3.14159);
}

namespace {
// Steps a stream of the sample times through `duration` in steps of `dt` and keeps what arrives, with the time of
// arrival.
struct Arrival
{
  double sampled_at{};
  double arrived_at{};
};

auto arrivals_of(sim::SampleStream<double>& stream, double duration, double dt) -> std::vector<Arrival>
{
  std::vector<Arrival> arrivals;
  const int steps = static_cast<int>(std::round(duration / dt));
  for (int i = 0; i <= steps; ++i) {
    const double time = i * dt;
    if (stream.due(time)) { stream.push(time, time); }
    for (const auto& sample : stream.arrived(time)) { arrivals.push_back({ .sampled_at = sample.value, .arrived_at = time }); }
  }
  return arrivals;
}
}// namespace

TEST_CASE("Sample stream: a stream samples at its rate from its phase", "[sensor_errors]")
{
  sim::SampleStream<double> stream{ { .rate = 10.0, .phase = 0.03 }, 1 };

  const auto arrivals = arrivals_of(stream, 1.0, 0.01);

  REQUIRE(arrivals.size() == 10);
  CHECK(arrivals[0].sampled_at == Approx(0.03));
  CHECK(arrivals[9].sampled_at == Approx(0.93));
}

TEST_CASE("Sample stream: a sample arrives one latency after it is taken", "[sensor_errors]")
{
  sim::SampleStream<double> stream{ { .rate = 5.0, .latency = 0.15 }, 1 };

  const auto arrivals = arrivals_of(stream, 1.0, 0.01);

  REQUIRE(arrivals.size() >= 4);
  for (const auto& arrival : arrivals) { CHECK(arrival.arrived_at - arrival.sampled_at == Approx(0.15).margin(1e-9)); }
}

TEST_CASE("Sample stream: jitter delays each sample by a varying amount, never less than the latency",
  "[sensor_errors]")
{
  sim::SampleStream<double> stream{ { .rate = 20.0, .latency = 0.05, .jitter = 0.02 }, 3 };

  const auto arrivals = arrivals_of(stream, 20.0, 0.001);

  double least = 1.0;
  double most = 0.0;
  for (const auto& arrival : arrivals) {
    least = std::min(least, arrival.arrived_at - arrival.sampled_at);
    most = std::max(most, arrival.arrived_at - arrival.sampled_at);
  }
  CHECK(least >= 0.05 - 1e-9);
  CHECK(most > 0.08);
}

TEST_CASE("Sample stream: a stream drops the stated fraction of its samples", "[sensor_errors]")
{
  sim::SampleStream<double> stream{ { .rate = 100.0, .dropout = 0.2 }, 5 };

  const auto arrivals = arrivals_of(stream, 100.0, 0.01);

  CHECK(static_cast<double>(arrivals.size()) == Approx(8000.0).epsilon(0.03));
}
