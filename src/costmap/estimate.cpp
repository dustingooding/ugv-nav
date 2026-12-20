#include "costmap/estimate.hpp"

#include <algorithm>
#include <ranges>

namespace costmap {

namespace {
  auto is_certain(const Estimate& estimate) -> bool { return estimate.confidence >= 1.0; }

  // The unweighted mean of the certain estimates.
  auto mean_of_certain(std::span<const Estimate> estimates) -> double
  {
    double sum = 0.0;
    int count = 0;
    for (const auto& estimate : estimates | std::views::filter(is_certain)) {
      sum += estimate.value;
      ++count;
    }
    return sum / count;
  }

  // The mean weighted by the odds c / (1 − c) of each confidence. No estimate is certain.
  auto odds_weighted_mean(std::span<const Estimate> estimates) -> double
  {
    double weighted_sum = 0.0;
    double total_weight = 0.0;
    for (const auto& estimate : estimates) {
      const double confidence = std::max(0.0, estimate.confidence);
      const double odds = confidence / (1.0 - confidence);
      weighted_sum += odds * estimate.value;
      total_weight += odds;
    }
    return total_weight > 0.0 ? weighted_sum / total_weight : 0.0;
  }
}// namespace

auto fuse(std::span<const Estimate> estimates) -> Estimate
{
  double doubt = 1.0;
  for (const auto& estimate : estimates) { doubt *= 1.0 - std::clamp(estimate.confidence, 0.0, 1.0); }
  const double confidence = 1.0 - doubt;
  if (confidence <= 0.0) { return {}; }
  const double value =
    std::ranges::any_of(estimates, is_certain) ? mean_of_certain(estimates) : odds_weighted_mean(estimates);
  return { .value = value, .confidence = confidence };
}

}// namespace costmap
