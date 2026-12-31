#pragma once

#include <Eigen/Dense>

#include "control/terrain.hpp"
#include "sim/mujoco_world.hpp"

namespace sim {

struct GroundWindowParams
{
  double spacing{ 0.2 };// [m] between the samples of the ground
  double half_size{ 10.0 };// [m] from the middle of the window to its edge
};

// The ground around a vehicle as the height field of a MujocoWorld: a square of samples of the terrain. MuJoCo sees it
// in the frame of the window, whose origin is at the middle of the square and at its lowest height. A new middle gives a
// new window. All windows have their samples on one grid of the map, so the ground does not change where two overlap.
class GroundWindow
{
public:
  explicit GroundWindow(const GroundWindowParams& params) : params_{ params } {}

  // Adds the height field to a model that is not yet compiled. It has no heights before `sample`.
  void add_to(mjSpec& specification) const;
  // Puts the middle of the window near (x, y) and samples the terrain into the height field of the world.
  void sample(MujocoWorld& world, const control::Terrain& terrain, double x, double y);
  // Whether (x, y) is so far from the middle that the window must follow.
  [[nodiscard]] auto needs_to_follow(double x, double y) const -> bool;

  // [m] The origin of the window in the map frame.
  [[nodiscard]] auto origin() const -> const Eigen::Vector3d& { return origin_; }

private:
  [[nodiscard]] auto samples_to_edge() const -> int;

  GroundWindowParams params_;
  Eigen::Vector3d origin_{ Eigen::Vector3d::Zero() };
};

}// namespace sim
