#include "control/geodesy.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <Eigen/Dense>

namespace control {

namespace {
  constexpr double semi_major_axis = 6378137.0;
  constexpr double flattening = 1.0 / 298.257223563;
  constexpr double eccentricity_squared = flattening * (2.0 - flattening);

  auto radians(double degrees) -> double { return degrees * std::numbers::pi / 180.0; }
  auto degrees(double radians) -> double { return radians * 180.0 / std::numbers::pi; }

  auto prime_vertical_radius(double latitude) -> double
  {
    const double s = std::sin(latitude);
    return semi_major_axis / std::sqrt(1.0 - eccentricity_squared * s * s);
  }

  auto to_ecef(const GeodeticPosition& position) -> Eigen::Vector3d
  {
    const double latitude = radians(position.latitude_deg);
    const double longitude = radians(position.longitude_deg);
    const double radius = prime_vertical_radius(latitude);
    const double horizontal = (radius + position.altitude) * std::cos(latitude);
    return { horizontal * std::cos(longitude),
      horizontal * std::sin(longitude),
      (radius * (1.0 - eccentricity_squared) + position.altitude) * std::sin(latitude) };
  }

  // Fixed-point iteration on latitude. It converges to much less than a micrometer in a few steps.
  auto to_geodetic_from_ecef(const Eigen::Vector3d& ecef) -> GeodeticPosition
  {
    const double horizontal = std::hypot(ecef.x(), ecef.y());
    double latitude = std::atan2(ecef.z(), horizontal * (1.0 - eccentricity_squared));
    for (int iteration = 0; iteration < 8; ++iteration) {
      const double radius = prime_vertical_radius(latitude);
      latitude = std::atan2(ecef.z() + eccentricity_squared * radius * std::sin(latitude), horizontal);
    }
    const double sin_latitude = std::sin(latitude);
    // This altitude formula stays well conditioned at the poles.
    const double altitude = horizontal * std::cos(latitude) + ecef.z() * sin_latitude
                            - semi_major_axis * std::sqrt(1.0 - eccentricity_squared * sin_latitude * sin_latitude);
    return { .latitude_deg = degrees(latitude),
      .longitude_deg = degrees(std::atan2(ecef.y(), ecef.x())),
      .altitude = altitude };
  }

  // Rows are the east, north and up unit vectors expressed in ECEF.
  auto ecef_to_enu_rotation(const GeodeticPosition& origin) -> Eigen::Matrix3d
  {
    const double latitude = radians(origin.latitude_deg);
    const double longitude = radians(origin.longitude_deg);
    const double sin_lat = std::sin(latitude), cos_lat = std::cos(latitude);
    const double sin_lon = std::sin(longitude), cos_lon = std::cos(longitude);
    Eigen::Matrix3d rotation;
    rotation << -sin_lon, cos_lon, 0.0,
      -sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat,
      cos_lat * cos_lon, cos_lat * sin_lon, sin_lat;
    return rotation;
  }

  auto to_enu(const GeodeticPosition& origin, const GeodeticPosition& position) -> Eigen::Vector3d
  {
    return ecef_to_enu_rotation(origin) * (to_ecef(position) - to_ecef(origin));
  }

  auto from_enu(const GeodeticPosition& origin, const Eigen::Vector3d& enu) -> GeodeticPosition
  {
    return to_geodetic_from_ecef(to_ecef(origin) + ecef_to_enu_rotation(origin).transpose() * enu);
  }
}// namespace

MapFrame::MapFrame(GeodeticPosition origin) : origin_{ origin } {}

auto MapFrame::to_map(const GeodeticPosition& position) const -> Waypoint
{
  const auto enu = to_enu(origin_, position);
  return { .x = enu.x(), .y = enu.y() };
}

auto MapFrame::to_geodetic(const Waypoint& point) const -> GeodeticPosition
{
  // Choose the "up" coordinate that puts the point at the datum altitude. Altitude changes about 1:1 with up.
  double up = 0.0;
  GeodeticPosition position{};
  for (int iteration = 0; iteration < 5; ++iteration) {
    position = from_enu(origin_, { point.x, point.y, up });
    up -= position.altitude - origin_.altitude;
  }
  position = from_enu(origin_, { point.x, point.y, up });
  return position;
}

auto datum_covering(std::span<const GeodeticPosition> points, const MapFrame& current, double max_range)
  -> MapFrame
{
  const bool all_in_range = std::ranges::all_of(points, [&](const GeodeticPosition& position) {
    const auto point = current.to_map(position);
    return std::hypot(point.x, point.y) <= max_range;
  });
  if (all_in_range or points.empty()) { return current; }
  return MapFrame{ points.front() };
}

}// namespace control
