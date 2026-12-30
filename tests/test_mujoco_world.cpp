#include <algorithm>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "sim/mujoco_world.hpp"

using Catch::Approx;
using sim::MujocoWorld;

namespace {

constexpr double gravity{ 9.81 };
constexpr double time_step{ 0.002 };
constexpr double half_height{ 0.1 };
constexpr double mass{ 10.0 };

struct DeleteSpecification
{
  void operator()(mjSpec* specification) const { mj_deleteSpec(specification); }
};
using Specification = std::unique_ptr<mjSpec, DeleteSpecification>;

// A box of 10 kg, 0.4 m by 0.3 m by 0.2 m, with its center at `height` over flat ground.
auto box_over_ground(double height) -> Specification
{
  Specification specification{ mj_makeSpec() };
  specification->option.timestep = time_step;
  specification->option.gravity[2] = -gravity;

  auto* world = mjs_findBody(specification.get(), "world");
  auto* ground = mjs_addGeom(world, nullptr);
  ground->type = mjGEOM_PLANE;
  std::ranges::copy(std::vector{ 50.0, 50.0, 1.0 }, ground->size);

  auto* box = mjs_addBody(world, nullptr);
  box->pos[2] = height;
  mjs_addFreeJoint(box);
  auto* shape = mjs_addGeom(box, nullptr);
  shape->type = mjGEOM_BOX;
  std::ranges::copy(std::vector{ 0.2, 0.15, half_height }, shape->size);
  shape->mass = mass;
  return specification;
}

void run(MujocoWorld& world, double duration)
{
  const double end = world.state().time + duration - 0.5 * time_step;
  while (world.state().time < end) { world.step(); }
}

auto height(const MujocoWorld& world) -> double { return world.state().qpos[2]; }

auto positions(const MujocoWorld& world) -> std::vector<double>
{
  return { world.state().qpos, world.state().qpos + world.model().nq };
}

}// namespace

TEST_CASE("A box in the air falls with gravity", "[mujoco]")
{
  MujocoWorld world{ *box_over_ground(2.0) };
  run(world, 0.5);
  REQUIRE(height(world) == Approx(2.0 - 0.5 * gravity * 0.5 * 0.5).margin(0.01));
}

TEST_CASE("A box that fell comes to rest on the ground", "[mujoco]")
{
  MujocoWorld world{ *box_over_ground(0.5) };
  run(world, 3.0);
  REQUIRE(height(world) == Approx(half_height).margin(0.002));
  REQUIRE(world.state().qvel[2] == Approx(0.0).margin(1e-4));
}

TEST_CASE("The ground carries the weight of a box at rest", "[mujoco]")
{
  MujocoWorld world{ *box_over_ground(half_height) };
  run(world, 3.0);
  REQUIRE(world.state().qfrc_constraint[2] == Approx(mass * gravity).epsilon(0.001));
}

TEST_CASE("Two equal worlds move to the same bits", "[mujoco]")
{
  const auto fall = [] {
    MujocoWorld world{ *box_over_ground(0.5) };
    world.state().qvel[0] = 1.0;
    world.state().qvel[4] = 3.0;
    run(world, 2.0);
    return positions(world);
  };
  REQUIRE(fall() == fall());
}

TEST_CASE("A specification that is not valid gives an error with its cause", "[mujoco]")
{
  const auto specification = box_over_ground(0.5);
  auto* body = mjs_addBody(mjs_findBody(specification.get(), "world"), nullptr);
  mjs_addFreeJoint(body);
  REQUIRE_THROWS_MATCHES(
    MujocoWorld{ *specification }, std::runtime_error, Catch::Matchers::MessageMatches(Catch::Matchers::ContainsSubstring("mass")));
}

TEST_CASE("A force that is not finite stops the simulation with an error", "[mujoco]")
{
  MujocoWorld world{ *box_over_ground(0.5) };
  world.step();
  world.state().qfrc_applied[0] = std::numeric_limits<double>::quiet_NaN();
  REQUIRE_THROWS_AS(world.step(), std::runtime_error);
}

TEST_CASE("After an error the state does not go back to the start", "[mujoco]")
{
  MujocoWorld world{ *box_over_ground(0.5) };
  run(world, 0.1);
  world.state().qfrc_applied[0] = std::numeric_limits<double>::quiet_NaN();
  REQUIRE_THROWS_AS(world.step(), std::runtime_error);
  REQUIRE(world.state().time >= 0.1 - 0.5 * time_step);
}
