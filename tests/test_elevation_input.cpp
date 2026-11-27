#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <limits>

#include <nlohmann/json.hpp>

#include "app/elevation_input.hpp"

using Catch::Approx;
using nlohmann::json;

namespace {
// A well-formed 3x2 grid request: 6 heights, row-major.
auto valid_body() -> json
{
  return json{ { "origin_x", -10.0 },
    { "origin_y", 5.0 },
    { "spacing", 2.5 },
    { "columns", 3 },
    { "rows", 2 },
    { "heights", { 0.0, 1.0, 2.0, 3.0, 4.0, 5.0 } } };
}
}// namespace

TEST_CASE("parse_height_grid: accepts a well-formed grid and copies its fields", "[elevation_input]")
{
  const auto grid = control::app::parse_height_grid(valid_body());

  REQUIRE(grid.has_value());
  CHECK(grid->origin_x == Approx(-10.0));
  CHECK(grid->origin_y == Approx(5.0));
  CHECK(grid->spacing == Approx(2.5));
  CHECK(grid->columns == 3);
  CHECK(grid->rows == 2);
  CHECK(grid->heights.size() == 6);
  CHECK(grid->height(-10.0, 5.0) == Approx(0.0));
  CHECK(grid->height(-5.0, 5.0) == Approx(2.0));
}

TEST_CASE("parse_height_grid: rejects a heights array whose length is not columns*rows", "[elevation_input]")
{
  auto body = valid_body();
  body["heights"] = { 0.0, 1.0, 2.0 };// 3 values for a 3x2 grid

  const auto grid = control::app::parse_height_grid(body);

  CHECK_FALSE(grid.has_value());
}

TEST_CASE("parse_height_grid: rejects dimensions smaller than a single cell", "[elevation_input]")
{
  auto body = valid_body();
  body["columns"] = 1;
  body["heights"] = { 0.0, 1.0 };

  CHECK_FALSE(control::app::parse_height_grid(body).has_value());
}

TEST_CASE("parse_height_grid: rejects a non-positive spacing", "[elevation_input]")
{
  auto body = valid_body();
  body["spacing"] = 0.0;

  CHECK_FALSE(control::app::parse_height_grid(body).has_value());
}

TEST_CASE("parse_height_grid: rejects a non-finite height sample", "[elevation_input]")
{
  auto body = valid_body();
  body["heights"] = { 0.0, 1.0, 2.0, 3.0, 4.0, std::numeric_limits<double>::infinity() };

  CHECK_FALSE(control::app::parse_height_grid(body).has_value());
}

TEST_CASE("parse_height_grid: rejects dimensions beyond the sanity cap", "[elevation_input]")
{
  auto body = valid_body();
  body["columns"] = 100000;
  body["rows"] = 100000;

  CHECK_FALSE(control::app::parse_height_grid(body).has_value());
}
