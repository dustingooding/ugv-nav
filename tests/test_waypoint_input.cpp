#include <catch2/catch_test_macros.hpp>

#include "app/waypoint_input.hpp"

using app::parse_geodetic_position;
using app::parse_waypoint_request;
using app::WaypointFrame;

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

TEST_CASE("parse_waypoint_request loads points without a kind as required")
{
  const auto request = parse_waypoint_request({ { "frame", "map" }, { "points", { { 1.0, 2.0 }, { 3.0, 4.0 } } } });
  REQUIRE(request.has_value());
  const auto resolved = app::resolve_waypoints(*request, control::MapFrame{ { .latitude_deg = 35.0, .longitude_deg = -106.0 } });
  REQUIRE(resolved.points.size() == 2);
  CHECK(resolved.points[0].kind == control::WaypointKind::required);
  CHECK(resolved.points[1].kind == control::WaypointKind::required);
}

TEST_CASE("parse_waypoint_request loads a point given with a kind as that kind")
{
  const nlohmann::json body{ { "frame", "map" },
    { "points",
      nlohmann::json::array({ nlohmann::json::array({ 1.0, 2.0 }),
        nlohmann::json{ { "point", { 3.0, 4.0 } }, { "kind", "suggested" } },
        nlohmann::json::array({ 5.0, 6.0 }) }) } };

  const auto request = parse_waypoint_request(body);

  REQUIRE(request.has_value());
  const auto resolved = app::resolve_waypoints(*request, control::MapFrame{ { .latitude_deg = 35.0, .longitude_deg = -106.0 } });
  REQUIRE(resolved.points.size() == 3);
  CHECK(resolved.points[1].x == 3.0);
  CHECK(resolved.points[1].kind == control::WaypointKind::suggested);
  CHECK(resolved.points[2].kind == control::WaypointKind::required);
}

TEST_CASE("parse_waypoint_request loads a geodetic point given with a kind as that kind")
{
  const nlohmann::json body{ { "frame", "wgs84" },
    { "points",
      nlohmann::json::array({ nlohmann::json::array({ 35.0, -106.0 }),
        nlohmann::json{ { "point", { 35.001, -106.0 } }, { "kind", "suggested" } } }) } };

  const auto request = parse_waypoint_request(body);

  REQUIRE(request.has_value());
  const auto resolved = app::resolve_waypoints(*request, control::MapFrame{ { .latitude_deg = 35.0, .longitude_deg = -106.0 } });
  REQUIRE(resolved.points.size() == 2);
  CHECK(resolved.points[1].kind == control::WaypointKind::suggested);
}

TEST_CASE("parse_waypoint_request reports an unknown waypoint kind as an error")
{
  const nlohmann::json body{ { "frame", "map" },
    { "points", nlohmann::json::array({ nlohmann::json{ { "point", { 3.0, 4.0 } }, { "kind", "optional" } } }) } };

  const auto request = parse_waypoint_request(body);

  REQUIRE_FALSE(request.has_value());
  CHECK(request.error() == "waypoint kind must be 'required' or 'suggested'");
}
