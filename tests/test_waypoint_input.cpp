#include <catch2/catch_approx.hpp>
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

TEST_CASE("parse_waypoint_request takes how far the vehicle can go beside the route")
{
  const auto request = app::parse_waypoint_request({ { "points", { { 0.0, 0.0 }, { 10.0, 0.0 } } }, { "most_offset", 1.5 } });
  REQUIRE(request.has_value());
  CHECK(request->most_offset == 1.5);
}

TEST_CASE("parse_waypoint_request without an offset leaves it to the vehicle")
{
  const auto request = app::parse_waypoint_request({ { "points", { { 0.0, 0.0 }, { 10.0, 0.0 } } } });
  REQUIRE(request.has_value());
  CHECK_FALSE(request->most_offset.has_value());
}

TEST_CASE("parse_waypoint_request reports a negative offset as an error")
{
  const auto request = app::parse_waypoint_request({ { "points", { { 0.0, 0.0 }, { 10.0, 0.0 } } }, { "most_offset", -1.0 } });
  REQUIRE_FALSE(request.has_value());
  CHECK(request.error().find("most_offset") != std::string::npos);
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
  const auto points = app::resolve_waypoints(*request, control::MapFrame{ { .latitude_deg = 35.0, .longitude_deg = -106.0 } });
  REQUIRE(points.size() == 2);
  CHECK(points[0].kind == control::WaypointKind::required);
  CHECK(points[1].kind == control::WaypointKind::required);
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
  const auto points = app::resolve_waypoints(*request, control::MapFrame{ { .latitude_deg = 35.0, .longitude_deg = -106.0 } });
  REQUIRE(points.size() == 3);
  CHECK(points[1].x == 3.0);
  CHECK(points[1].kind == control::WaypointKind::suggested);
  CHECK(points[2].kind == control::WaypointKind::required);
}

TEST_CASE("parse_waypoint_request loads a geodetic point given with a kind as that kind")
{
  const nlohmann::json body{ { "frame", "wgs84" },
    { "points",
      nlohmann::json::array({ nlohmann::json::array({ 35.0, -106.0 }),
        nlohmann::json{ { "point", { 35.001, -106.0 } }, { "kind", "suggested" } } }) } };

  const auto request = parse_waypoint_request(body);

  REQUIRE(request.has_value());
  const auto points = app::resolve_waypoints(*request, control::MapFrame{ { .latitude_deg = 35.0, .longitude_deg = -106.0 } });
  REQUIRE(points.size() == 2);
  CHECK(points[1].kind == control::WaypointKind::suggested);
}

TEST_CASE("parse_waypoint_request reports an unknown waypoint kind as an error")
{
  const nlohmann::json body{ { "frame", "map" },
    { "points", nlohmann::json::array({ nlohmann::json{ { "point", { 3.0, 4.0 } }, { "kind", "optional" } } }) } };

  const auto request = parse_waypoint_request(body);

  REQUIRE_FALSE(request.has_value());
  CHECK(request.error() == "waypoint kind must be 'required' or 'suggested'");
}

namespace {
  const control::GeodeticPosition session_datum{ .latitude_deg = 35.0, .longitude_deg = -106.0 };
  const control::GeodeticPosition other_datum{ .latitude_deg = 35.1, .longitude_deg = -106.0 };// about 11 km north
  const control::MapFrame session_map{ session_datum };

  auto request_of(const nlohmann::json& body) -> app::WaypointRequest { return parse_waypoint_request(body).value(); }

  void check_same_place(const control::Waypoint& point, const control::Waypoint& expected)
  {
    CHECK(point.x == Catch::Approx(expected.x).margin(1e-3));
    CHECK(point.y == Catch::Approx(expected.y).margin(1e-3));
  }
}// namespace

TEST_CASE("A geodetic point with another datum keeps its place on the earth")
{
  const auto points = app::resolve_waypoints(request_of({ { "frame", "wgs84" },
                                               { "points", { { 35.001, -106.0 }, { 35.002, -106.0 } } },
                                               { "datum", { 35.1, -106.0 } } }),
    session_map);

  REQUIRE(points.size() == 2);
  check_same_place(points[0], session_map.to_map({ .latitude_deg = 35.001, .longitude_deg = -106.0 }));
}

TEST_CASE("A geodetic point far from the datum is on the map of the session")
{
  const auto points = app::resolve_waypoints(
    request_of({ { "frame", "wgs84" }, { "points", { { 36.0, -106.0 }, { 36.001, -106.0 } } } }), session_map);

  REQUIRE(points.size() == 2);
  check_same_place(points[0], session_map.to_map({ .latitude_deg = 36.0, .longitude_deg = -106.0 }));
}

TEST_CASE("A map point with another datum moves to its place on the map of the session")
{
  const nlohmann::json body{ { "frame", "map" }, { "points", { { 0.0, 0.0 }, { 50.0, 0.0 } } }, { "datum", { 35.1, -106.0 } } };

  const auto points = app::resolve_waypoints(request_of(body), session_map);

  REQUIRE(points.size() == 2);
  check_same_place(points[0], session_map.to_map(other_datum));
  CHECK(points[1].x - points[0].x == Catch::Approx(50.0).margin(1e-2));
}

TEST_CASE("A route alone goes on the map with its own datum")
{
  const auto map = app::map_of_route(
    request_of({ { "points", { { 0.0, 0.0 }, { 50.0, 0.0 } } }, { "datum", { 35.1, -106.0 } } }), session_map);

  CHECK(map.origin().latitude_deg == other_datum.latitude_deg);
}

TEST_CASE("A route alone that is far from the default datum goes on a map at its first point")
{
  const auto map = app::map_of_route(
    request_of({ { "frame", "wgs84" }, { "points", { { 36.0, -106.0 }, { 36.001, -106.0 } } } }), session_map);

  CHECK(map.origin().latitude_deg == 36.0);
}

TEST_CASE("A route alone that is near the default datum goes on the default map")
{
  const auto map = app::map_of_route(
    request_of({ { "frame", "wgs84" }, { "points", { { 35.001, -106.0 }, { 35.002, -106.0 } } } }), session_map);

  CHECK(map.origin().latitude_deg == session_datum.latitude_deg);
}
