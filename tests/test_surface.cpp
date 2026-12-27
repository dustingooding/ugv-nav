#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <utility>

#include "control/surface.hpp"

using Catch::Approx;

namespace {
const control::SurfaceField patchy{ .grip = 1.0,
  .drag = 1.0,
  .patches = { { .x = 10.0, .y = 0.0, .radius = 5.0, .grip = 0.2, .drag = 1.0 },
    { .x = -20.0, .y = 0.0, .radius = 4.0, .grip = 1.0, .drag = 6.0 } } };

// A stream that comes from the north, bends at the origin and leaves to the east.
const control::SurfaceField with_stream{ .grip = 1.0,
  .drag = 1.0,
  .patches = {},
  .strips = { { .points = { { 0.0, 30.0 }, { 0.0, 0.0 }, { 40.0, 0.0 } },
    .width = 2.0,
    .edge = 0.5,
    .grip = 0.4,
    .drag = 5.0 } } };
}// namespace

TEST_CASE("Surface: default field is uniform full grip and nominal drag", "[surface]")
{
  const control::SurfaceField dry{};

  CHECK(dry.at(0.0, 0.0).grip == Approx(1.0));
  CHECK(dry.at(100.0, -50.0).grip == Approx(1.0));
  CHECK(dry.at(100.0, -50.0).drag == Approx(1.0));
}

TEST_CASE(
  "Surface: a slick patch lowers grip at its center and recovers with "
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

TEST_CASE("Surface: a strip has its condition over its width, along each part of its line", "[surface]")
{
  for (const auto& [x, y] : { std::pair{ 0.0, 20.0 }, { 0.9, 20.0 }, { 0.0, 0.0 }, { 25.0, 0.0 }, { 25.0, -0.9 } }) {
    CHECK(with_stream.at(x, y).grip == Approx(0.4));
    CHECK(with_stream.at(x, y).drag == Approx(5.0));
  }
}

TEST_CASE("Surface: the ground beside a strip blends into the ground around it", "[surface]")
{
  const double at_the_edge = with_stream.at(25.0, -1.5).grip;

  CHECK(at_the_edge > 0.4);
  CHECK(at_the_edge < 1.0);
  CHECK(with_stream.at(25.0, -4.0).grip == Approx(1.0).margin(1e-6));
  CHECK(with_stream.at(25.0, -4.0).drag == Approx(1.0).margin(1e-6));
}

TEST_CASE("Surface: a strip ends at the ends of its line", "[surface]")
{
  CHECK(with_stream.at(45.0, 0.0).grip == Approx(1.0).margin(1e-6));
  CHECK(with_stream.at(0.0, 35.0).grip == Approx(1.0).margin(1e-6));
}

TEST_CASE("Surface: a strip without an edge ends at its width", "[surface]")
{
  auto field = with_stream;
  field.strips[0].edge = 0.0;

  CHECK(field.at(25.0, 1.0).grip == Approx(0.4));
  CHECK(field.at(25.0, 1.01).grip == Approx(1.0));
}

TEST_CASE("Surface: a strip without a line changes nothing", "[surface]")
{
  const control::SurfaceField field{ .patches = {}, .strips = { { .points = {}, .grip = 0.1 } } };

  CHECK(field.at(0.0, 0.0).grip == Approx(1.0));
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
