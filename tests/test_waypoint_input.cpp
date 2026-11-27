#include <catch2/catch_test_macros.hpp>

#include "app/waypoint_input.hpp"

using control::app::parse_geodetic_position;
using control::app::parse_waypoint_request;
using control::app::WaypointFrame;

TEST_CASE("parse_waypoint_request accepts a valid map-frame request")
{
  const auto request = parse_waypoint_request({ { "frame", "map" }, { "points", { { 1.0, 2.0 }, { 3.0, 4.0 } } } });
  REQUIRE(request.has_value());
  CHECK(request->frame == WaypointFrame::map);
  CHECK(request->map_points.size() == 2);
}

TEST_CASE("parse_waypoint_request reports an unknown frame as an error")
{
  const auto request = parse_waypoint_request({ { "frame", "ecef" }, { "points", nlohmann::json::array() } });
  REQUIRE_FALSE(request.has_value());
  CHECK(request.error() == "frame must be 'map' or 'wgs84'");
}

TEST_CASE("parse_waypoint_request propagates an out-of-range geodetic point")
{
  const auto request =
    parse_waypoint_request({ { "frame", "wgs84" }, { "points", { { 120.0, 10.0 } } } });
  REQUIRE_FALSE(request.has_value());
  CHECK(request.error().starts_with("latitude out of range"));
}

TEST_CASE("parse_geodetic_position accepts a valid coordinate")
{
  const auto position = parse_geodetic_position({ 35.0, -106.0 });
  REQUIRE(position.has_value());
  CHECK(position->latitude_deg == 35.0);
  CHECK(position->longitude_deg == -106.0);
}

TEST_CASE("parse_geodetic_position reports out-of-range latitude")
{
  const auto position = parse_geodetic_position({ 120.0, 10.0 });
  REQUIRE_FALSE(position.has_value());
  CHECK(position.error().starts_with("latitude out of range"));
}

TEST_CASE("parse_geodetic_position reports out-of-range longitude")
{
  const auto position = parse_geodetic_position({ 10.0, 200.0 });
  REQUIRE_FALSE(position.has_value());
  CHECK(position.error().starts_with("longitude out of range"));
}
