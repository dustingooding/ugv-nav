#pragma once

#include <span>

namespace costmap {

// A value from one source, and the confidence of that source in it: 0 (nothing known) to 1 (certain). For example,
// a GIS map is moderate, an accurate sensor is high, and an inference is low.
struct Estimate
{
  double value{};
  double confidence{};

  auto operator==(const Estimate&) const -> bool = default;
};

// The estimates of one property from independent sources, fused into one.
// - The value is the mean, weighted by the odds of each confidence, c / (1 − c). A confident source thus dominates,
//   and a source of confidence 1 overrules all sources of less confidence.
// - The confidence is 1 − Π(1 − cᵢ): each source removes its share of the doubt that is left.
// With no source of confidence above zero, the result has confidence zero.
auto fuse(std::span<const Estimate> estimates) -> Estimate;

}// namespace costmap
