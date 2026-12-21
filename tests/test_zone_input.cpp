#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>

#include "app/zone_input.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;
using nlohmann::json;

namespace {
const control::MapFrame greenwich{ { .latitude_deg = 51.4778, .longitude_deg = -0.0015 } };

auto zones_of(const char* text) -> std::expected<std::vector<costmap::Zone>, std::string>
{
  return app::parse_zone_request(json::parse(text)).and_then([](const app::ZoneRequest& request) {
    return app::resolve_zones(request, greenwich);
  });
}
}// namespace

TEST_CASE("Zones in the map frame are read as they are given", "[zone_input]")
{
  const auto zones = zones_of(R"({ "zones": [
    { "name": "pond", "kind": "keep_out", "boundary": [[1, 2], [5, 2], [5, 8]] },
    { "kind": "keep_in", "boundary": [[-9, -9], [9, -9], [9, 9]] } ] })");

  REQUIRE(zones.has_value());
  REQUIRE(zones->size() == 2);
  CHECK(zones->front() == costmap::Zone{ "pond", costmap::ZoneKind::keep_out, { { 1, 2 }, { 5, 2 }, { 5, 8 } } });
  CHECK(zones->back().kind == costmap::ZoneKind::keep_in);
  CHECK(zones->back().name == "keep_in_2");
}

TEST_CASE("Zones in wgs84 are placed in the map frame", "[zone_input]")
{
  const auto corner = greenwich.to_geodetic({ .x = 30.0, .y = -20.0 });
  const json body{ { "frame", "wgs84" },
    { "zones",
      { { { "kind", "keep_out" },
        { "boundary",
          { { corner.latitude_deg, corner.longitude_deg },
            { corner.latitude_deg + 1e-4, corner.longitude_deg },
            { corner.latitude_deg, corner.longitude_deg + 1e-4 } } } } } } };

  const auto zones = zones_of(body.dump().c_str());

  REQUIRE(zones.has_value());
  CHECK(zones->front().boundary.front().x == Approx(30.0).margin(1e-3));
  CHECK(zones->front().boundary.front().y == Approx(-20.0).margin(1e-3));
}

TEST_CASE("A zone that is no simple polygon, or that has no kind, is refused with its number or name", "[zone_input]")
{
  const auto crossed =
    zones_of(R"({ "zones": [{ "name": "bow", "kind": "keep_out", "boundary": [[0, 0], [4, 4], [4, 0], [0, 4]] }] })");
  REQUIRE_FALSE(crossed.has_value());
  CHECK(crossed.error().contains("bow"));

  const auto no_kind = zones_of(R"({ "zones": [{ "boundary": [[0, 0], [4, 0], [4, 4]] }] })");
  REQUIRE_FALSE(no_kind.has_value());
  CHECK(no_kind.error().starts_with("zone 1:"));

  CHECK_FALSE(zones_of(R"({ "zones": [{ "kind": "keep_out", "boundary": [[0], [4, 0], [4, 4]] }] })").has_value());
  CHECK_FALSE(zones_of(R"({ "frame": "utm", "zones": [] })").has_value());
}

TEST_CASE("Zones survive the way to JSON and back", "[zone_input]")
{
  const std::vector<costmap::Zone> zones{ { "pond", costmap::ZoneKind::keep_out, { { 1, 2 }, { 5, 2 }, { 5, 8 } } } };
  const json body{ { "zones", app::zones_to_json(zones) } };
  CHECK(zones_of(body.dump().c_str()) == zones);
}

TEST_CASE("Zones declared for the session are the active ones and leave the zone sets of the files", "[zone_input]")
{
  auto settings = shipped::settings();
  const auto files = settings.zone_sets.size();
  const std::vector<costmap::Zone> zones{ { "pond", costmap::ZoneKind::keep_out, { { 1, 2 }, { 5, 2 }, { 5, 8 } } } };

  app::declare_zones(settings, zones);
  app::declare_zones(settings, zones);

  CHECK(app::active_zones(settings) == zones);
  CHECK(settings.zone_sets.size() == files + 1);
  app::declare_zones(settings, {});
  CHECK(app::active_zones(settings).empty());
}
