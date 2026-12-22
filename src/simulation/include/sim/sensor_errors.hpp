#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <random>
#include <vector>

#include "control/sensor_spec.hpp"

namespace sim {

using control::ClockModel;
using control::ErrorModel;
using control::StreamTiming;


// The errors of one channel over a run: reading = round((1 + scale)·truth + bias + walk + markov + white).
class ErrorProcess
{
public:
  ErrorProcess(const ErrorModel& model, std::uint32_t seed);

  // The reading of `truth`, `dt` after the last reading. The slow parts move over `dt` first.
  auto read(double truth, double dt) -> double;

private:
  auto normal() -> double { return std::normal_distribution<double>{ 0.0, 1.0 }(random_); }

  ErrorModel model_;
  std::mt19937 random_;
  double scale_factor_{ 1.0 };
  double bias_{};
  double walk_{};
  double markov_{};
};

// The clock of a sensor or a device that stamps its samples.
class SourceClock
{
public:
  explicit SourceClock(const ClockModel& model) : model_{ model } {}

  // The stamp of the source clock at true time `time`. A resolution rounds it down, as a counter does.
  [[nodiscard]] auto stamp(double time) const -> double;

private:
  ClockModel model_;
};

template<typename T> struct StreamSample
{
  T value;
  double sampled_at{};// [s] true time
  double arrives_at{};// [s] true time
};

// The timing of the samples of one sensor: when it samples, which samples it drops, and when each one arrives. With
// jitter, samples can arrive out of order.
template<typename T> class SampleStream
{
public:
  SampleStream(const StreamTiming& timing, std::uint32_t seed) : timing_{ timing }, random_{ seed } {}

  // True when the sensor takes a sample at `time`: the first call at or after the next sample time.
  [[nodiscard]] auto due(double time) -> bool
  {
    constexpr double tolerance{ 1e-9 };
    if (timing_.rate <= 0.0 or time + tolerance < next_time()) { return false; }
    while (next_time() <= time + tolerance) { ++count_; }
    return true;
  }

  // Sends `value`, which the sensor took at `sampled_at`, unless the stream drops it.
  void push(T value, double sampled_at)
  {
    if (timing_.dropout > 0.0 and std::uniform_real_distribution<double>{ 0.0, 1.0 }(random_) < timing_.dropout) {
      return;
    }
    const double delay =
      timing_.latency + timing_.jitter * std::abs(std::normal_distribution<double>{ 0.0, 1.0 }(random_));
    in_flight_.push_back({ .value = std::move(value), .sampled_at = sampled_at, .arrives_at = sampled_at + delay });
  }

  // The samples that arrived by `time`, in the order of their arrival.
  [[nodiscard]] auto arrived(double time) -> std::vector<StreamSample<T>>
  {
    constexpr double tolerance{ 1e-9 };
    std::vector<StreamSample<T>> arrived;
    std::erase_if(in_flight_, [&](StreamSample<T>& sample) {
      if (sample.arrives_at > time + tolerance) { return false; }
      arrived.push_back(std::move(sample));
      return true;
    });
    std::ranges::stable_sort(arrived, {}, &StreamSample<T>::arrives_at);
    return arrived;
  }

  void reset()
  {
    count_ = 0;
    in_flight_.clear();
  }

private:
  [[nodiscard]] auto next_time() const -> double { return timing_.phase + static_cast<double>(count_) / timing_.rate; }

  StreamTiming timing_;
  std::mt19937 random_;
  std::int64_t count_{};
  std::deque<StreamSample<T>> in_flight_;
};

}// namespace sim
