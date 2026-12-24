#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <vector>

#include "control/pose_smoother.hpp"

using Catch::Approx;

namespace {
constexpr double dt = 0.01;

auto estimate_at(double time, const Eigen::Vector2d& steps) -> control::StateEstimate
{
  auto estimate = control::exact_estimate({}, time);
  estimate.position_steps = steps;
  return estimate;
}

// The offsets for a position that steps by `step` at 1 s and by `second` at `second_at`.
auto offsets(const Eigen::Vector2d& step, const Eigen::Vector2d& second = { 0, 0 }, double second_at = 1e9)
  -> std::vector<Eigen::Vector2d>
{
  control::PoseSmoother smoother;
  std::vector<Eigen::Vector2d> result;
  for (int cycle = 0; cycle < 1000; ++cycle) {
    const double time = cycle * dt;
    Eigen::Vector2d steps = Eigen::Vector2d::Zero();
    if (time >= 1.0) { steps += step; }
    if (time >= second_at) { steps += second; }
    result.push_back(smoother.update(estimate_at(time, steps)));
  }
  return result;
}
}// namespace

TEST_CASE("The smooth position has no offset from an estimate that does not step", "[pose_smoother]")
{
  for (const auto& offset : offsets({ 0, 0 })) { CHECK(offset.isZero(0.0)); }
}

TEST_CASE("At a step of the estimate, the smooth position stays where it was", "[pose_smoother]")
{
  const auto offset = offsets({ 0.0, 1.0 });

  CHECK(offset[99].isZero(0.0));
  CHECK(offset[100].y() == Approx(-1.0));
}

TEST_CASE("The offset of a step of 1 m runs out in about 3.4 s, within the acceleration", "[pose_smoother]")
{
  const auto offset = offsets({ 0.0, 1.0 });

  CHECK(offset[100 + 300].norm() > 0.001);
  CHECK(offset[100 + 345].isZero(0.0));
  double highest = 0.0;
  for (std::size_t i = 102; i < 440; ++i) {
    highest = std::max(highest, (offset[i + 1] - 2.0 * offset[i] + offset[i - 1]).norm() / (dt * dt));
  }
  CHECK(highest < 0.52);
}

TEST_CASE("A second step while the first runs out leaves the smooth position with no step", "[pose_smoother]")
{
  const Eigen::Vector2d second{ 0.5, 0.5 };
  const auto offset = offsets({ 0.0, 1.0 }, second, 2.0);

  const Eigen::Vector2d moved = offset[200] + second - offset[199];
  CHECK(moved.norm() < 0.02);
  CHECK(offset.back().isZero(0.0));
}

TEST_CASE("A step that is too large does not run out", "[pose_smoother]")
{
  CHECK(offsets({ 0.0, 6.0 })[100].isZero(0.0));
}

TEST_CASE("After a reset, the steps before it do not count", "[pose_smoother]")
{
  control::PoseSmoother smoother;
  (void)smoother.update(estimate_at(0.0, { 0, 0 }));
  smoother.reset();

  CHECK(smoother.update(estimate_at(0.1, { 0, 1 })).isZero(0.0));
}
