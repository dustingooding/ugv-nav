#pragma once

#include <Eigen/Dense>

namespace control {

// Where one frame of the ground plane lies in another: it turns a point by `rotation` [rad] and then moves it by
// `translation` [m]. A heading turns by `rotation`.
struct FrameTransform
{
  Eigen::Vector2d translation{ Eigen::Vector2d::Zero() };
  double rotation{};

  [[nodiscard]] auto apply(const Eigen::Vector2d& point) const -> Eigen::Vector2d
  {
    return Eigen::Rotation2Dd{ rotation } * point + translation;
  }

  [[nodiscard]] auto inverse() const -> FrameTransform
  {
    return { .translation = -(Eigen::Rotation2Dd{ -rotation } * translation), .rotation = -rotation };
  }

  // The transform that applies `inner` first and then this one.
  [[nodiscard]] auto after(const FrameTransform& inner) const -> FrameTransform
  {
    return { .translation = apply(inner.translation), .rotation = rotation + inner.rotation };
  }

  auto operator==(const FrameTransform&) const -> bool = default;
};

}// namespace control
