#include <algorithm>
#include <cmath>
#include <memory>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/terrain.hpp"
#include "sim/ground_window.hpp"

using Catch::Approx;
using control::Terrain;
using sim::GroundWindow;
using sim::MujocoWorld;

namespace {

struct DeleteSpecification
{
  void operator()(mjSpec* specification) const { mj_deleteSpec(specification); }
};

auto world_with(const GroundWindow& window) -> MujocoWorld
{
  const std::unique_ptr<mjSpec, DeleteSpecification> specification{ mj_makeSpec() };
  window.add_to(*specification);
  return MujocoWorld{ *specification };
}

auto hills() -> Terrain
{
  return { .grade_east = 0.05, .hills = { { .x = 30.0, .y = 10.0, .height = 3.0, .radius = 10.0 } } };
}

// The height of the ground of MuJoCo at a point of the map, from a ray straight down.
auto ground_height(const MujocoWorld& world, const GroundWindow& window, double x, double y) -> double
{
  constexpr double above{ 50.0 };
  const Eigen::Vector3d from{ x - window.origin().x(), y - window.origin().y(), above };
  const Eigen::Vector3d down{ 0.0, 0.0, -1.0 };
  mj_kinematics(&world.model(), const_cast<mjData*>(&world.state()));
  int geom{ -1 };
  const double distance =
    mj_ray(&world.model(), &world.state(), from.data(), down.data(), nullptr, 1, -1, &geom, nullptr);
  REQUIRE(geom == 0);
  return window.origin().z() + above - distance;
}

}// namespace

TEST_CASE("The window has the heights of the terrain", "[ground_window]")
{
  GroundWindow window{ {} };
  auto world = world_with(window);
  const auto terrain = hills();
  window.sample(world, terrain, 28.33, 7.77);
  for (const auto& [x, y] : { std::pair{ 28.33, 7.77 }, std::pair{ 35.123, 3.456 }, std::pair{ 20.05, 15.55 } }) {
    REQUIRE(ground_height(world, window, x, y) == Approx(terrain.height(x, y)).margin(1e-3));
  }
}

TEST_CASE("Two windows give the same ground where they overlap", "[ground_window]")
{
  GroundWindow first{ {} };
  GroundWindow second{ {} };
  auto world_of_first = world_with(first);
  auto world_of_second = world_with(second);
  first.sample(world_of_first, hills(), 20.0, 10.0);
  second.sample(world_of_second, hills(), 31.234, 4.567);
  REQUIRE(ground_height(world_of_first, first, 27.018, 8.542)
          == Approx(ground_height(world_of_second, second, 27.018, 8.542)).margin(1e-5));
}

TEST_CASE("The window follows a vehicle that is halfway to its edge", "[ground_window]")
{
  GroundWindow window{ { .spacing = 0.1, .half_size = 20.0 } };
  auto world = world_with(window);
  window.sample(world, {}, 5.0, 5.0);
  REQUIRE_FALSE(window.needs_to_follow(14.0, 5.0));
  REQUIRE(window.needs_to_follow(5.0, 15.5));
}
