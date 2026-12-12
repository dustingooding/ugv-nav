#pragma once

#include <array>

#include "control/path.hpp"

namespace control {

// A position and heading in the map plane.
struct Pose
{
  double x{};
  double y{};
  double yaw{};
};

// The shortest path between two poses for a vehicle that drives forward and turns no tighter than a radius (Dubins,
// 1957). It has at most three segments. Each segment is a turn at that radius or a straight line.
class DubinsPath
{
public:
  enum class Segment { left, straight, right };

  DubinsPath(Pose start, double turning_radius, std::array<Segment, 3> segments, std::array<double, 3> lengths);

  [[nodiscard]] auto length() const -> double;
  // The point at `distance` along the path, clamped to its ends, with its heading and curvature.
  [[nodiscard]] auto sample(double distance) const -> PathPoint;

private:
  Pose start_;
  double turning_radius_;
  std::array<Segment, 3> segments_;
  std::array<double, 3> lengths_;// [m]
};

auto shortest_dubins_path(const Pose& start, const Pose& goal, double turning_radius) -> DubinsPath;

}// namespace control
