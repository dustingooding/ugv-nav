#pragma once

#include <span>

#include "control/path.hpp"

namespace control {

// WGS-84 position. Altitude is height above the ellipsoid.
struct GeodeticPosition
{
  double latitude_deg{};
  double longitude_deg{};
  double altitude{};
};

// The earth -> map transform, with ROS REP-105 frame names and REP-103 axes:
//   earth  WGS-84 / Earth-centered, Earth-fixed
//   map    east-north-up plane tangent to the ellipsoid at a datum: x = east, y = north [m], yaw CCW from east
// Planning, control and simulation all use `map`. This class is the only conversion to and from lat/lon. Conversions
// go through ECEF and are exact. Within a few km, the map plane agrees with the ground to millimeters.
class MapFrame
{
public:
  explicit MapFrame(GeodeticPosition origin);

  [[nodiscard]] auto to_map(const GeodeticPosition& position) const -> Waypoint;
  // The geodetic position at the datum altitude, with east and north coordinates `point`.
  [[nodiscard]] auto to_geodetic(const Waypoint& point) const -> GeodeticPosition;
  [[nodiscard]] auto origin() const -> const GeodeticPosition& { return origin_; }

private:
  GeodeticPosition origin_;
};

// Returns `current` if every point is within `max_range` meters of its datum. Else returns a map frame with its datum
// at the first point.
auto datum_covering(std::span<const GeodeticPosition> points, const MapFrame& current, double max_range)
  -> MapFrame;

}// namespace control
