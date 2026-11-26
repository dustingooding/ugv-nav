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

// The earth -> map transform, following ROS REP-105 frame names and REP-103 axes:
//   earth  WGS-84 / Earth-centred, Earth-fixed
//   map    east-north-up plane tangent to the ellipsoid at a datum: x = east, y = north [m], yaw CCW from east
// Planning, control and simulation all happen in `map`; this class is the only translation to and from lat/lon.
// Conversions go through ECEF and are exact; the map plane matches the ground to millimetres within a few km.
class MapFrame
{
public:
  explicit MapFrame(GeodeticPosition origin);

  [[nodiscard]] auto to_map(const GeodeticPosition& position) const -> Waypoint;
  // The geodetic position at the datum's altitude whose east/north coordinates are `point`.
  [[nodiscard]] auto to_geodetic(const Waypoint& point) const -> GeodeticPosition;
  [[nodiscard]] auto origin() const -> const GeodeticPosition& { return origin_; }

private:
  GeodeticPosition origin_;
};

// `current` if every point lies within `max_range` metres of its datum; otherwise a map frame anchored at the first point.
auto datum_covering(std::span<const GeodeticPosition> points, const MapFrame& current, double max_range)
  -> MapFrame;

}// namespace control
