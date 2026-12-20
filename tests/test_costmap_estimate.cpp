#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <vector>

#include "costmap/estimate.hpp"

using Catch::Approx;
using costmap::Estimate;
using costmap::fuse;

TEST_CASE("fuse: one source gives its own value and confidence", "[costmap][estimate]")
{
  const auto fused = fuse(std::vector<Estimate>{ { .value = 0.4, .confidence = 0.6 } });
  CHECK(fused.value == Approx(0.4));
  CHECK(fused.confidence == Approx(0.6));
}

TEST_CASE("fuse: no source gives no confidence", "[costmap][estimate]")
{
  CHECK(fuse(std::vector<Estimate>{}).confidence == 0.0);
}

TEST_CASE("fuse: a confident source dominates an inference", "[costmap][estimate]")
{
  const Estimate sensed_slippery{ .value = 0.2, .confidence = 0.9 };
  const Estimate inferred_dry{ .value = 1.0, .confidence = 0.2 };
  const auto fused = fuse(std::vector{ sensed_slippery, inferred_dry });
  CHECK(fused.value < 0.25);
  CHECK(fused.value > 0.2);
}

TEST_CASE("fuse: a source of confidence 1 overrules the others", "[costmap][estimate]")
{
  const auto fused = fuse(std::vector<Estimate>{ { .value = 5.0, .confidence = 1.0 }, { .value = 0.0, .confidence = 0.9 } });
  CHECK(fused.value == Approx(5.0));
  CHECK(fused.confidence == Approx(1.0));
}

TEST_CASE("fuse: sources of confidence 1 share the value equally", "[costmap][estimate]")
{
  const auto fused = fuse(std::vector<Estimate>{ { .value = 2.0, .confidence = 1.0 }, { .value = 4.0, .confidence = 1.0 } });
  CHECK(fused.value == Approx(3.0));
}

TEST_CASE("fuse: independent sources add their confidence", "[costmap][estimate]")
{
  const auto fused = fuse(std::vector<Estimate>{ { .value = 1.0, .confidence = 0.6 }, { .value = 1.0, .confidence = 0.5 } });
  CHECK(fused.confidence == Approx(0.8));
}

TEST_CASE("fuse: a source of no confidence changes nothing", "[costmap][estimate]")
{
  const auto fused = fuse(std::vector<Estimate>{ { .value = 0.4, .confidence = 0.6 }, { .value = 9.0, .confidence = 0.0 } });
  CHECK(fused.value == Approx(0.4));
  CHECK(fused.confidence == Approx(0.6));
}
