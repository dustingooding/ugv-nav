#include <algorithm>
#include <cmath>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "sim/elastic_tire.hpp"
#include "sim/tire.hpp"

using Catch::Approx;
using sim::ContactMotion;
using sim::ElasticTire;
using sim::ElasticTireParams;
using sim::TireForce;
using sim::TractionCurve;

namespace {

constexpr double dt{ 0.002 };
constexpr double load{ 28.5 };
constexpr double dry{ 0.9 };
constexpr double ice{ 0.1 };

auto x_maxx_tire() -> ElasticTireParams
{
  return { .traction = { .longitudinal_stiffness = 8.0, .cornering_stiffness = 8.0, .sliding_fraction = 0.75 } };
}

// The force after `duration` of one motion.
auto settled(const ContactMotion& motion, double mu, double duration = 2.0) -> TireForce
{
  ElasticTire tire{ x_maxx_tire() };
  TireForce force;
  for (double time = 0.0; time < duration; time += dt) { force = tire.update(motion, load, mu, dt); }
  return force;
}

// The brush curve: the fraction of the grip at `slip`, a fraction of the peak slip.
auto brush(double slip) -> double { return 1.0 - std::pow(1.0 - std::min(slip, 1.0), 3); }

}// namespace

TEST_CASE("In steady rolling, the elastic tire gives the brush curve along its heading", "[elastic_tire]")
{
  const double speed = GENERATE(1.0, 4.0, 18.0);
  const double mu = GENERATE(dry, ice);
  const double fraction = GENERATE(-0.8, -0.2, 0.05, 0.5, 0.95);
  const double peak = sim::peak_slip(x_maxx_tire().traction, mu).ratio;
  // The slip is measured against the faster of the wheel and the ground.
  const double ratio = fraction * peak;
  const double slip_speed = ratio > 0.0 ? speed * ratio / (1.0 - ratio) : speed * ratio;

  const auto force = settled({ .ground_speed = speed, .slip_speed = slip_speed }, mu);

  REQUIRE(force.drive == Approx(std::copysign(brush(std::abs(fraction)) * mu * load, fraction)).epsilon(0.01));
  REQUIRE(force.lateral == Approx(0.0).margin(1e-9));
}

TEST_CASE("Past the peak slip, the elastic tire gives the sliding force of the plant's tire", "[elastic_tire]")
{
  const double mu = GENERATE(dry, ice);
  const double slip_speed = GENERATE(-3.0, 4.0, 20.0);
  const double lateral_speed = GENERATE(0.0, 1.5);
  const auto traction = x_maxx_tire().traction;
  const auto expected =
    sim::sliding_force(4.0, 4.0 + slip_speed, lateral_speed, {}, mu * load, sim::peak_slip(traction, mu), traction);

  const auto force = settled({ .ground_speed = 4.0, .slip_speed = slip_speed, .lateral_speed = lateral_speed }, mu);

  REQUIRE(force.drive == Approx(expected.drive).epsilon(0.01));
  REQUIRE(force.lateral == Approx(expected.lateral).margin(0.01));
}

TEST_CASE("A tire that moves to its left pushes its wheel to the right", "[elastic_tire]")
{
  REQUIRE(settled({ .ground_speed = 4.0, .lateral_speed = 0.2 }, dry).lateral < -1.0);
}

TEST_CASE("The deflection builds up over the relaxation length", "[elastic_tire]")
{
  const ContactMotion motion{ .ground_speed = 1.0, .slip_speed = 0.001 };
  const double length = x_maxx_tire().relaxation_length;
  ElasticTire tire{ x_maxx_tire() };
  for (double distance = 0.0; distance < length; distance += motion.ground_speed * dt) {
    tire.update(motion, load, dry, dt);
  }
  const double steady = length * motion.slip_speed / (motion.ground_speed + motion.slip_speed);
  REQUIRE(tire.deflection().x() / steady == Approx(1.0 - std::exp(-1.0)).margin(0.02));
}

TEST_CASE("At rest, a tire that is pushed across past its grip slides", "[elastic_tire]")
{
  const auto force = settled({ .lateral_speed = 0.1 }, dry);
  REQUIRE(force.lateral == Approx(-0.75 * dry * load));
}

TEST_CASE("At rest, a deflected tire holds its force", "[elastic_tire]")
{
  ElasticTire tire{ x_maxx_tire() };
  for (int i = 0; i < 100; ++i) { tire.update({ .slip_speed = -0.02 }, load, dry, dt); }
  const double held = tire.update({}, load, dry, dt).drive;
  for (int i = 0; i < 10'000; ++i) { tire.update({}, load, dry, dt); }
  REQUIRE(held < -1.0);
  REQUIRE(tire.update({}, load, dry, dt).drive == Approx(held));
}

TEST_CASE("The deflection stops at the peak of the curve", "[elastic_tire]")
{
  ElasticTire tire{ x_maxx_tire() };
  for (int i = 0; i < 5'000; ++i) { tire.update({ .ground_speed = 4.0, .slip_speed = -4.0 }, load, dry, dt); }
  const auto params = x_maxx_tire();
  REQUIRE(tire.deflection().norm()
          <= 1.001 * params.relaxation_length * sim::peak_slip(params.traction, dry).ratio);
}

TEST_CASE("The elastic tire never gives more force than its grip", "[elastic_tire]")
{
  ElasticTire tire{ x_maxx_tire() };
  double most = 0.0;
  for (int i = 0; i < 5'000; ++i) {
    const double time = i * dt;
    const auto force = tire.update({ .ground_speed = 3.0 * std::sin(time),
                                     .slip_speed = 4.0 * std::cos(17.0 * time),
                                     .lateral_speed = 2.0 * std::sin(23.0 * time) },
      load,
      dry,
      dt);
    most = std::max(most, std::hypot(force.drive, force.lateral));
  }
  REQUIRE(most > 0.7 * dry * load);
  REQUIRE(most <= dry * load * (1.0 + 1e-9));
}

TEST_CASE("A tire in the air has no force and no deflection", "[elastic_tire]")
{
  ElasticTire tire{ x_maxx_tire() };
  for (int i = 0; i < 100; ++i) { tire.update({ .ground_speed = 1.0, .slip_speed = 0.1 }, load, dry, dt); }
  const auto force = tire.update({ .ground_speed = 1.0, .slip_speed = 0.1 }, 0.0, dry, dt);
  REQUIRE(force.drive == 0.0);
  REQUIRE(force.lateral == 0.0);
  REQUIRE(tire.deflection().norm() == 0.0);
}
