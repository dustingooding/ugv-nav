#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/surface.hpp"

using Catch::Approx;

namespace {
const control::SurfaceField patchy{ .grip = 1.0,
  .drag = 1.0,
  .patches = { { .x = 10.0, .y = 0.0, .radius = 5.0, .grip = 0.2, .drag = 1.0 },
    { .x = -20.0, .y = 0.0, .radius = 4.0, .grip = 1.0, .drag = 6.0 } } };
}// namespace

TEST_CASE("Surface: default field is uniform full grip and nominal drag", "[surface]")
{
  const control::SurfaceField dry{};

  CHECK(dry.at(0.0, 0.0).grip == Approx(1.0));
  CHECK(dry.at(100.0, -50.0).grip == Approx(1.0));
  CHECK(dry.at(100.0, -50.0).drag == Approx(1.0));
}

TEST_CASE(
  "Surface: a slick patch lowers grip at its centre and recovers with "
  "distance",
  "[surface]")
{
  CHECK(patchy.at(10.0, 0.0).grip == Approx(0.2));
  CHECK(patchy.at(13.0, 0.0).grip > 0.2);
  CHECK(patchy.at(13.0, 0.0).grip < 1.0);
  CHECK(patchy.at(60.0, 0.0).grip == Approx(1.0).margin(1e-6));
}

TEST_CASE("Surface: a muddy patch raises drag without touching grip", "[surface]")
{
  CHECK(patchy.at(-20.0, 0.0).drag == Approx(6.0));
  CHECK(patchy.at(-20.0, 0.0).grip == Approx(1.0));
}

TEST_CASE(
  "Surface: an effective body scales traction and rolling resistance "
  "by the local condition",
  "[surface]")
{
  const control::VehicleBody body{
    .mass = 1000.0, .rolling_resistance = 0.02, .drag_area = 0.6, .traction_coefficient = 0.9
  };

  const auto wet = control::with_surface(body, { .grip = 0.3, .drag = 1.0 });
  const auto muddy = control::with_surface(body, { .grip = 1.0, .drag = 5.0 });

  CHECK(wet.traction_coefficient == Approx(0.27));
  CHECK(wet.rolling_resistance == Approx(0.02));
  CHECK(muddy.rolling_resistance == Approx(0.10));
  CHECK(muddy.drag_area == Approx(0.6));
}
