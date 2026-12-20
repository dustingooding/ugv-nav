#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <ranges>
#include <vector>

#include <Eigen/Dense>

#include "shipped_vehicles.hpp"

using Catch::Approx;

namespace {
struct Extent
{
  double length{};
  double width{};
};

auto extent_of(const std::vector<Eigen::Vector2d>& outline) -> Extent
{
  const auto [min_x, max_x] = std::ranges::minmax(outline | std::views::transform([](const auto& p) { return p.x(); }));
  const auto [min_y, max_y] = std::ranges::minmax(outline | std::views::transform([](const auto& p) { return p.y(); }));
  return { .length = max_x - min_x, .width = max_y - min_y };
}
}// namespace

TEST_CASE("Vehicle outlines: the F-150 outline has its published length and width", "[vehicle_outline]")
{
  const auto extent = extent_of(shipped::f150().plant.chassis.outline);
  CHECK(extent.length == Approx(5.885).margin(0.01));
  CHECK(extent.width == Approx(2.03).margin(0.01));
}

TEST_CASE("Vehicle outlines: the F-150 outline holds both axles", "[vehicle_outline]")
{
  const auto& outline = shipped::f150().plant.chassis.outline;
  const double front_axle = shipped::f150().plant.axles.front.translation().x();
  const auto max_x = std::ranges::max(outline | std::views::transform([](const auto& p) { return p.x(); }));
  const auto min_x = std::ranges::min(outline | std::views::transform([](const auto& p) { return p.x(); }));
  CHECK(min_x < 0.0);
  CHECK(max_x > front_axle);
}

TEST_CASE("Vehicle outlines: the Warthog outline has its published length and width", "[vehicle_outline]")
{
  const auto extent = extent_of(shipped::warthog().plant.chassis.outline);
  CHECK(extent.length == Approx(1.52).margin(0.01));
  CHECK(extent.width == Approx(1.38).margin(0.01));
}

TEST_CASE("Vehicle outlines: the X-Maxx outline has its published length and width", "[vehicle_outline]")
{
  const auto extent = extent_of(shipped::x_maxx().plant.chassis.outline);
  CHECK(extent.length == Approx(0.779).margin(0.01));
  CHECK(extent.width == Approx(0.540).margin(0.01));
}

namespace {
auto y_of(const Eigen::Isometry3d& pose) -> double { return pose.translation().y(); }

// Each wheel pair straddles its axle's middle contact at the same x.
void check_wheels_on_axles(const control::Axles& axles)
{
  CHECK(axles.front_left.translation().x() == Approx(axles.front.translation().x()));
  CHECK(axles.front_right.translation().x() == Approx(axles.front.translation().x()));
  CHECK(axles.rear_left.translation().x() == Approx(axles.rear.translation().x()));
  CHECK(axles.rear_right.translation().x() == Approx(axles.rear.translation().x()));
  CHECK((y_of(axles.front_left) + y_of(axles.front_right)) / 2.0 == Approx(y_of(axles.front)).margin(1e-9));
  CHECK((y_of(axles.rear_left) + y_of(axles.rear_right)) / 2.0 == Approx(y_of(axles.rear)).margin(1e-9));
}
}// namespace

TEST_CASE("Vehicle outlines: the F-150 wheels sit on its axles at the published tracks", "[vehicle_outline]")
{
  const auto& axles = shipped::f150().plant.axles;
  check_wheels_on_axles(axles);
  CHECK(y_of(axles.front_left) - y_of(axles.front_right) == Approx(67.9 * 0.0254).margin(0.001));
  CHECK(y_of(axles.rear_left) - y_of(axles.rear_right) == Approx(68.3 * 0.0254).margin(0.001));
}

TEST_CASE("Vehicle outlines: the X-Maxx wheels sit on its axles at the published track", "[vehicle_outline]")
{
  const auto& axles = shipped::x_maxx().plant.axles;
  check_wheels_on_axles(axles);
  CHECK(y_of(axles.front_left) - y_of(axles.front_right) == Approx(0.540).margin(0.001));
  CHECK(y_of(axles.rear_left) - y_of(axles.rear_right) == Approx(0.540).margin(0.001));
}
