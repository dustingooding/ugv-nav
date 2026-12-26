#pragma once

#include "costmap/costmap.hpp"

namespace control {

// The poses of a vehicle that turns onto a heading at a radius, or in place when that is 0, and then drives straight on.
class HeadingWalk
{
public:
  static constexpr double check_step = 0.25;// [m] the longest step on a turn

  // The walk starts at `start` and turns onto `heading` [rad] at `radius` [m].
  HeadingWalk(const costmap::Pose& start, double heading, double radius);

  [[nodiscard]] auto pose() const -> const costmap::Pose& { return pose_; }
  // [m] From the start. A turn in place adds nothing.
  [[nodiscard]] auto distance() const -> double { return distance_; }
  [[nodiscard]] auto turns() const -> bool;
  // Moves on by one step: on a turn, a small part of it, and then `straight` [m].
  void advance(double straight = check_step);

private:
  costmap::Pose pose_;
  double to_turn_;// [rad]
  double radius_;
  double distance_{};
};

}// namespace control
