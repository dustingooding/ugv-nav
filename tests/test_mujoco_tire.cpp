#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "sim/mujoco_tire.hpp"
#include "sim/mujoco_world.hpp"
#include "sim/tire.hpp"

using Catch::Approx;
using sim::ElasticTireParams;
using sim::MujocoTire;
using sim::MujocoWorld;

namespace {

constexpr double gravity{ 9.81 };
constexpr double radius{ 0.107 };
// A quarter of the X-Maxx on one wheel, and a quarter of its rotating mass (0.2 of the vehicle).
constexpr double mass{ 11.62 / 4.0 };
constexpr double wheel_mass{ 0.6 };
constexpr double rotating_mass{ 0.2 * mass };
constexpr double dry{ 0.9 };
constexpr double ice{ 0.1 };

const control::Terrain level_ground{};

enum class Spin { free, locked };

struct DeleteSpecification
{
  void operator()(mjSpec* specification) const { mj_deleteSpec(specification); }
};

struct RigSetup
{
  Spin spin{ Spin::free };
  double slope{ 0.0 };// [rad] the ground falls toward -x, or toward the right with `across`
  bool across{ false };
  double time_step{ 0.002 };
};

// The degrees of freedom of the rig: a cart that slides along, across and up, and the turn of its wheel.
enum Dof { along, sideways, up, spin };

void add_slide(mjsBody* body, const std::vector<double>& axis)
{
  auto* joint = mjs_addJoint(body, nullptr);
  joint->type = mjJNT_SLIDE;
  std::ranges::copy(axis, joint->axis);
}

auto make_world(const RigSetup& setup) -> MujocoWorld
{
  const std::unique_ptr<mjSpec, DeleteSpecification> specification{ mj_makeSpec() };
  auto& option = specification->option;
  option.timestep = setup.time_step;
  option.integrator = mjINT_IMPLICITFAST;
  // The slope turns gravity, not the ground.
  option.gravity[0] = setup.across ? 0.0 : -gravity * std::sin(setup.slope);
  option.gravity[1] = setup.across ? -gravity * std::sin(setup.slope) : 0.0;
  option.gravity[2] = -gravity * std::cos(setup.slope);

  auto* world = mjs_findBody(specification.get(), "world");
  auto* cart = mjs_addBody(world, nullptr);
  cart->pos[2] = radius;
  add_slide(cart, { 1.0, 0.0, 0.0 });
  add_slide(cart, { 0.0, 1.0, 0.0 });
  add_slide(cart, { 0.0, 0.0, 1.0 });
  cart->explicitinertial = 1;
  cart->mass = mass - wheel_mass;
  std::ranges::fill(cart->ipos, 0.0);
  std::ranges::copy(std::vector{ 0.01, 0.01, 0.01 }, cart->inertia);

  auto* wheel = mjs_addBody(cart, nullptr);
  if (setup.spin == Spin::free) {
    auto* axle = mjs_addJoint(wheel, nullptr);
    axle->type = mjJNT_HINGE;
    std::ranges::copy(std::vector{ 0.0, 1.0, 0.0 }, axle->axis);
  }
  wheel->explicitinertial = 1;
  wheel->mass = wheel_mass;
  std::ranges::fill(wheel->ipos, 0.0);
  const double spin_inertia = rotating_mass * radius * radius;
  std::ranges::copy(std::vector{ 0.6 * spin_inertia, spin_inertia, 0.6 * spin_inertia }, wheel->inertia);
  mjs_setName(wheel->element, "wheel");
  return MujocoWorld{ *specification };
}

auto tire_params() -> ElasticTireParams
{
  return { .traction = { .longitudinal_stiffness = 8.0, .cornering_stiffness = 8.0, .sliding_fraction = 0.75 } };
}

class Rig
{
public:
  explicit Rig(const RigSetup& setup) : world_{ make_world(setup) }, tire_{ world_, "wheel", { .grip = tire_params() } } {}

  // Runs for `duration` [s]. `before_step` can set speeds, and gives the drive torque of the wheel [N·m].
  void run(double duration, double mu, const std::function<double(Rig&)>& before_step = {})
  {
    const double end = world_.state().time + duration - 0.5 * world_.model().opt.timestep;
    while (world_.state().time < end) {
      const double torque = before_step ? before_step(*this) : 0.0;
      world_.step([&](MujocoWorld& world) {
        tire_.apply(world, { .terrain = level_ground }, mu);
        if (torque != 0.0) { world.state().qfrc_applied[spin] += torque; }
      });
    }
  }

  // Holds the speed of the cart and of the tire's surface.
  void hold(double speed, double lateral_speed, double wheel_speed)
  {
    velocity(along) = speed;
    velocity(sideways) = lateral_speed;
    velocity(spin) = wheel_speed / (radius + position(up));
  }

  auto velocity(Dof dof) -> double& { return world_.state().qvel[dof]; }
  auto position(Dof dof) -> double { return world_.state().qpos[dof]; }
  [[nodiscard]] auto tire() const -> const MujocoTire& { return tire_; }

private:
  MujocoWorld world_;
  MujocoTire tire_;
};

auto brush(double slip) -> double { return 1.0 - std::pow(1.0 - std::min(slip, 1.0), 3); }

auto degrees(double value) -> double { return value * std::numbers::pi / 180.0; }

}// namespace

TEST_CASE("A tire needs a wheel that is in the world", "[mujoco_tire]")
{
  const auto world = make_world({});
  REQUIRE_THROWS_AS((MujocoTire{ world, "no_such_wheel", {} }), std::invalid_argument);
}

TEST_CASE("The tire of a wheel at rest carries the weight", "[mujoco_tire]")
{
  Rig rig{ {} };
  rig.run(1.0, dry);
  REQUIRE(rig.tire().load() == Approx(mass * gravity).epsilon(0.001));
}

TEST_CASE("The tire is a spring under its load", "[mujoco_tire]")
{
  Rig rig{ {} };
  rig.run(3.0, dry);
  const sim::MujocoTireParams params;
  REQUIRE(rig.tire().rolling_radius() == Approx(params.radius - mass * gravity / params.stiffness).margin(1e-6));
}

TEST_CASE("On a wheel in MuJoCo, the drive follows the traction curve", "[mujoco_tire]")
{
  const double speed = GENERATE(1.0, 4.0);
  const double mu = GENERATE(dry, ice);
  const double fraction = GENERATE(-0.5, 0.05, 0.3, 0.7, 0.95);
  const double ratio = fraction * sim::peak_slip(tire_params().traction, mu).ratio;
  const double wheel_speed = ratio > 0.0 ? speed / (1.0 - ratio) : speed * (1.0 + ratio);
  Rig rig{ {} };

  rig.run(2.0, mu, [&](Rig& held) {
    held.hold(speed, 0.0, wheel_speed);
    return 0.0;
  });

  const double expected = std::copysign(brush(std::abs(fraction)) * mu, fraction);
  REQUIRE(rig.tire().force().drive / rig.tire().load() == Approx(expected).epsilon(0.05));
}

TEST_CASE("On a wheel in MuJoCo, the force across follows the traction curve", "[mujoco_tire]")
{
  const double speed = GENERATE(1.0, 4.0);
  const double mu = GENERATE(dry, ice);
  const double fraction = GENERATE(0.05, 0.3, 0.7, 0.95);
  const double slip = fraction * std::tan(sim::peak_slip(tire_params().traction, mu).angle);
  Rig rig{ {} };

  rig.run(2.0, mu, [&](Rig& held) {
    held.hold(speed, -slip * speed, speed);
    return 0.0;
  });

  REQUIRE(rig.tire().force().lateral / rig.tire().load() == Approx(brush(fraction) * mu).epsilon(0.05));
}

TEST_CASE("A locked wheel stands still on a slope", "[mujoco_tire]")
{
  const bool across = GENERATE(false, true);
  const auto dof = across ? sideways : along;
  Rig rig{ { .spin = Spin::locked, .slope = degrees(20.0), .across = across } };
  rig.run(3.0, dry);
  const double start = rig.position(dof);
  rig.run(20.0, dry);
  REQUIRE(std::abs(rig.position(dof) - start) < 0.001);
}

TEST_CASE("A locked wheel slides down a slope past its grip", "[mujoco_tire]")
{
  Rig rig{ { .spin = Spin::locked, .slope = degrees(20.0) } };
  rig.run(2.0, ice);
  REQUIRE(rig.position(along) < -1.0);
}

TEST_CASE("A free wheel rolls down a slope without slip", "[mujoco_tire]")
{
  Rig rig{ { .slope = degrees(5.0) } };
  rig.run(1.0, dry);
  // The turning wheel takes its part of the weight's pull.
  const double acceleration = gravity * std::sin(degrees(5.0)) * mass / (mass + rotating_mass);
  REQUIRE(rig.velocity(along) == Approx(-acceleration).epsilon(0.03));
  REQUIRE(rig.velocity(spin) * rig.tire().rolling_radius() == Approx(rig.velocity(along)).epsilon(0.03));
}

TEST_CASE("On ice, a wheel spins when its drive is more than the grip", "[mujoco_tire]")
{
  const double grip_torque = ice * mass * gravity * radius;
  const auto slip_after = [&](double torque) {
    Rig rig{ {} };
    rig.run(1.0, ice, [](Rig& held) { held.hold(2.0, 0.0, 2.0); return 0.0; });
    rig.run(1.0, ice, [&](Rig& held) { held.velocity(along) = 2.0; return torque; });
    return rig.tire().motion().slip_speed;
  };
  REQUIRE(slip_after(0.9 * grip_torque) < 0.05);
  REQUIRE(slip_after(1.1 * grip_torque) > 0.5);
}

TEST_CASE("A wheel that locks at speed stops in the distance of its sliding grip", "[mujoco_tire]")
{
  const double mu = GENERATE(dry, ice);
  Rig rig{ { .spin = Spin::locked } };
  rig.run(1.0, mu);
  const double start = rig.position(along);
  rig.velocity(along) = 4.0;
  rig.run(10.0, mu);
  const auto traction = tire_params().traction;
  const double strength = sim::sliding_fraction_at(1.0 / sim::peak_slip(traction, mu).ratio, traction);
  const double distance = 4.0 * 4.0 / (2.0 * strength * mu * gravity);
  REQUIRE(rig.position(along) - start == Approx(distance).margin(0.05));
  REQUIRE(rig.velocity(along) == Approx(0.0).margin(1e-4));
}

TEST_CASE("Half the time step gives the same stop", "[mujoco_tire]")
{
  const auto stop = [](double time_step) {
    Rig rig{ { .spin = Spin::locked, .time_step = time_step } };
    rig.run(1.0, dry);
    const double start = rig.position(along);
    rig.velocity(along) = 4.0;
    rig.run(5.0, dry);
    return rig.position(along) - start;
  };
  REQUIRE(stop(0.002) == Approx(stop(0.001)).margin(0.01));
}
