#include "sim/surface_contact.hpp"

#include <cmath>

namespace sim {

using control::Terrain;

namespace {
  auto tangential(const Eigen::Vector3d& vector, const Eigen::Vector3d& normal) -> Eigen::Vector3d
  {
    return vector - vector.dot(normal) * normal;
  }
}// namespace

auto contact_frame(const Terrain& terrain, double x, double y, double yaw) -> ContactFrame
{
  const auto slope = terrain.gradient(x, y);
  const Eigen::Vector3d normal = Eigen::Vector3d{ -slope.east, -slope.north, 1.0 }.normalized();
  const Eigen::Vector3d heading{ std::cos(yaw), std::sin(yaw), 0.0 };
  const Eigen::Vector3d forward = tangential(heading, normal).normalized();
  return { .normal = normal, .forward = forward, .left = normal.cross(forward) };
}

}// namespace sim
