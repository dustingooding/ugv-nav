#include "control/heading_walk.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace control {

HeadingWalk::HeadingWalk(const costmap::Pose& start, double heading, double radius)
  : pose_{ start }, to_turn_{ std::remainder(heading - start.yaw, 2.0 * std::numbers::pi) }, radius_{ radius }
{}

auto HeadingWalk::turns() const -> bool { return std::abs(to_turn_) > 1e-9; }

void HeadingWalk::advance(double straight)
{
  constexpr double pivot_step = std::numbers::pi / 36.0;// 5°
  double step = straight;
  if (turns()) {
    const double most = radius_ > 0.0 ? check_step / radius_ : pivot_step;
    const double turn = std::clamp(to_turn_, -most, most);
    step = radius_ * std::abs(turn);
    pose_.yaw += turn;
    to_turn_ -= turn;
  }
  pose_.x += step * std::cos(pose_.yaw);
  pose_.y += step * std::sin(pose_.yaw);
  distance_ += step;
}

}// namespace control
