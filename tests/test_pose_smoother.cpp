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
  estimate.odom_to_map.translation = steps;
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
    result.push_back(smoother.update(estimate_at(time, steps)).position);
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

  CHECK(smoother.update(estimate_at(0.1, { 0, 1 })).is_zero());
}

namespace {
constexpr double turn = 0.1;// [rad]
constexpr double speed = 8.0;// [m/s]

// An estimate whose vehicle drives east in `odom` at `speed`, 200 m from the origin. From 1 s on, `odom` lies in `map`
// turned by `turn` and moved by 0.5 m.
auto turned_estimate_at(double time) -> control::StateEstimate
{
  auto estimate = control::exact_estimate({}, time);
  if (time >= 1.0) { estimate.odom_to_map = { .translation = { 0.5, 0.0 }, .rotation = turn }; }
  const auto position = estimate.odom_to_map.apply({ 200.0 + speed * time, 0.0 });
  estimate.state = { .x = position.x(), .y = position.y(), .yaw = estimate.odom_to_map.rotation, .speed = speed };
  return estimate;
}
}// namespace

TEST_CASE("At a step of the heading, the smooth pose goes on where it was, and eases to the estimate", "[pose_smoother]")
{
  control::PoseSmoother smoother{ { .largest_offset = 50.0 } };
  std::vector<control::VehicleState> smooth;
  for (int cycle = 0; cycle < 3000; ++cycle) {
    const auto estimate = turned_estimate_at(cycle * dt);
    smooth.push_back(smoother.update(estimate).applied_to(estimate.state));
  }

  CHECK(smooth[100].x - smooth[99].x == Approx(speed * dt).margin(1e-6));
  CHECK(smooth[100].y == Approx(0.0).margin(1e-6));
  CHECK(smooth[100].yaw == Approx(0.0).margin(1e-9));
  CHECK(smooth.back().yaw == Approx(turn));
  for (std::size_t i = 101; i < smooth.size(); ++i) {
    CHECK((smooth[i].yaw - smooth[i - 1].yaw) / dt * speed < 0.52);
  }
}

TEST_CASE("A step of the heading that is too large does not run out", "[pose_smoother]")
{
  control::PoseSmoother smoother;
  auto estimate = control::exact_estimate({}, 0.0);
  (void)smoother.update(estimate);
  estimate.valid_at = 0.1;
  estimate.odom_to_map.rotation = 1.0;

  CHECK(smoother.update(estimate).is_zero());
}
