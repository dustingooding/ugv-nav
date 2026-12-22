#pragma once

#include <optional>

namespace estimation {

struct ClockMappingParams
{
  // [s] The least time from a sample to its arrival. One-way data cannot show it, so each source declares it.
  double least_latency{};
  double max_rate_error{ 1e-4 };// the largest rate error between the source clock and the local clock (1e-4: 100 ppm)
  double step{ 0.5 };// [s] a sample that is later than this by the mapping shows a step of the source clock
  int step_samples{ 5 };// this many such samples in a row start the mapping again
};

// Gives the local time of the stamps of one source clock. The arrival minus the stamp is the offset of the clock plus
// the latency of the sample, and the latency is never less than the least latency. Thus the least difference shows
// the offset, and the jitter of the other samples has no effect. The least difference rises at the largest rate error,
// so that the mapping follows a source clock that runs slow.
class ClockMapping
{
public:
  explicit ClockMapping(const ClockMappingParams& params) : params_{ params } {}

  // A sample with `stamp` [s] on the source clock arrived at `arrival` [s] on the local clock.
  void observe(double stamp, double arrival);

  // [s] The local time of `stamp`. Empty before the first sample.
  [[nodiscard]] auto local_time(double stamp) const -> std::optional<double>;

  void reset();

private:
  void start(double difference, double arrival);

  ClockMappingParams params_;
  std::optional<double> least_difference_;// [s] arrival minus stamp
  double last_arrival_{};
  int late_samples_{};// in a row
  double least_late_difference_{};// of these samples
};

}// namespace estimation
