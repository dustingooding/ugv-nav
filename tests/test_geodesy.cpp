#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <vector>

#include "control/geodesy.hpp"

using Catch::Approx;

namespace {
constexpr double semi_major_axis = 6378137.0;
constexpr double flattening = 1.0 / 298.257223563;
constexpr double eccentricity_squared = flattening * (2.0 - flattening);

auto radians(double degrees) -> double { return degrees * std::numbers::pi / 180.0; }

// Radii of curvature: an independent check of the ECEF/ENU conversion for small offsets.
auto meridian_radius(double latitude_deg) -> double
{
  const double s = std::sin(radians(latitude_deg));
  return semi_major_axis * (1.0 - eccentricity_squared) / std::pow(1.0 - eccentricity_squared * s * s, 1.5);
}

auto prime_vertical_radius(double latitude_deg) -> double
{
  const double s = std::sin(radians(latitude_deg));
  return semi_major_axis / std::sqrt(1.0 - eccentricity_squared * s * s);
}
}// namespace

TEST_CASE("Geodesy: the datum maps to the map origin", "[geodesy]")
{
  const control::MapFrame map_frame{ { .latitude_deg = 51.4779, .longitude_deg = -0.0015 } };

  const auto point_in_map = map_frame.to_map({ .latitude_deg = 51.4779, .longitude_deg = -0.0015 });

  CHECK(point_in_map.x == Approx(0.0).margin(1e-9));
  CHECK(point_in_map.y == Approx(0.0).margin(1e-9));
}

TEST_CASE("Geodesy: map x points east and y points north (REP-103)", "[geodesy]")
{
  const control::MapFrame map_frame{ { .latitude_deg = 30.0, .longitude_deg = -97.0 } };

  const auto east = map_frame.to_map({ .latitude_deg = 30.0, .longitude_deg = -96.999 });
  const auto north = map_frame.to_map({ .latitude_deg = 30.001, .longitude_deg = -97.0 });

  CHECK(east.x > 90.0);
  CHECK(std::abs(east.y) < 0.01);
  CHECK(north.y > 100.0);
  CHECK(std::abs(north.x) < 1e-6);
}

TEST_CASE("Geodesy: small offsets match the WGS-84 radii of curvature", "[geodesy]")
{
  for (const double latitude : { 0.0, 30.0, 60.0, -45.0 }) {
    const control::MapFrame map_frame{ { .latitude_deg = latitude, .longitude_deg = 10.0 } };
    constexpr double delta_deg = 1e-4;

    const auto north = map_frame.to_map({ .latitude_deg = latitude + delta_deg, .longitude_deg = 10.0 });
    const auto east = map_frame.to_map({ .latitude_deg = latitude, .longitude_deg = 10.0 + delta_deg });

    CHECK(north.y == Approx(meridian_radius(latitude) * radians(delta_deg)).margin(1e-3));
    CHECK(east.x == Approx(prime_vertical_radius(latitude) * std::cos(radians(latitude)) * radians(delta_deg)).margin(1e-3));
  }
}

TEST_CASE("Geodesy: map to geodetic round-trips to sub-millimeter over several kilometers", "[geodesy]")
{
  const control::MapFrame map_frame{ { .latitude_deg = -33.86, .longitude_deg = 151.21 } };
  const std::vector<control::Waypoint> points{ { 0, 0 }, { 5000, 0 }, { 0, -5000 }, { -3500, 4200 }, { 12.5, 0.25 } };

  for (const auto& point : points) {
    const auto point_in_map = map_frame.to_map(map_frame.to_geodetic(point));
    CHECK(point_in_map.x == Approx(point.x).margin(1e-4));
    CHECK(point_in_map.y == Approx(point.y).margin(1e-4));
  }
}

TEST_CASE("Geodesy: geodetic to map round-trips across the antimeridian", "[geodesy]")
{
  const control::MapFrame map_frame{ { .latitude_deg = -17.0, .longitude_deg = 179.999 } };
  const control::GeodeticPosition across{ .latitude_deg = -17.001, .longitude_deg = -179.999 };

  const auto point_in_map = map_frame.to_map(across);
  const auto back = map_frame.to_geodetic(point_in_map);

  CHECK(point_in_map.x > 200.0);
  CHECK(point_in_map.x < 220.0);
  CHECK(back.latitude_deg == Approx(across.latitude_deg).margin(1e-9));
  CHECK(back.longitude_deg == Approx(across.longitude_deg).margin(1e-9));
}

TEST_CASE("Geodesy: the datum is kept while every point is within range of it", "[geodesy]")
{
  const control::MapFrame current{ { .latitude_deg = 51.4779, .longitude_deg = -0.0015 } };
  const std::vector<control::GeodeticPosition> nearby{ { 51.48, 0.0 }, { 51.49, 0.01 } };

  const auto map_frame = control::datum_covering(nearby, current, 20'000.0);

  CHECK(map_frame.origin().latitude_deg == Approx(51.4779));
  CHECK(map_frame.origin().longitude_deg == Approx(-0.0015));
}

TEST_CASE("Geodesy: a new datum is anchored at the first point when any point is out of range", "[geodesy]")
{
  const control::MapFrame current{ { .latitude_deg = 51.4779, .longitude_deg = -0.0015 } };
  const std::vector<control::GeodeticPosition> far_away{ { 48.8584, 2.2945 }, { 48.8600, 2.2950 } };

  const auto map_frame = control::datum_covering(far_away, current, 20'000.0);

  CHECK(map_frame.origin().latitude_deg == Approx(48.8584));
  CHECK(map_frame.origin().longitude_deg == Approx(2.2945));
}
