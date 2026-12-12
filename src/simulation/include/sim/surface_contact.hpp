#pragma once

#include <Eigen/Dense>

#include "control/terrain.hpp"

namespace sim {

using control::Terrain;

// Orthonormal frame of the ground below the vehicle, in the east-north-up axes of the map: the surface normal, the
// heading projected into the surface, and the left direction.
struct ContactFrame
{
  Eigen::Vector3d normal;
  Eigen::Vector3d forward;
  Eigen::Vector3d left;
};

auto contact_frame(const Terrain& terrain, double x, double y, double yaw) -> ContactFrame;

}// namespace sim
