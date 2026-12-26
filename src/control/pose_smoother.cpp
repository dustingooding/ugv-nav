#include "control/pose_smoother.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace control {

// The quintic from the motion at the start to rest at zero after `duration`.
auto PoseSmoother::Blend::at(double time) const -> Motion
{
  const double t = time - started_at;
  if (t >= duration) { return {}; }
  const double d = duration;
  const auto& [offset, rate, acceleration] = start;
  const Eigen::Vector3d half = 0.5 * acceleration;
  const Eigen::Vector3d c3 = -(10.0 * offset + 6.0 * d * rate + 3.0 * d * d * half) / std::pow(d, 3);
  const Eigen::Vector3d c4 = (15.0 * offset + 8.0 * d * rate + 3.0 * d * d * half) / std::pow(d, 4);
  const Eigen::Vector3d c5 = -(6.0 * offset + 3.0 * d * rate + d * d * half) / std::pow(d, 5);
  return { .offset = offset + t * (rate + t * (half + t * (c3 + t * (c4 + t * c5)))),
    .rate = rate + t * (2.0 * half + t * (3.0 * c3 + t * (4.0 * c4 + t * 5.0 * c5))),
    .acceleration = 2.0 * half + t * (6.0 * c3 + t * (12.0 * c4 + t * 20.0 * c5)) };
}

namespace {
  auto offset_of(const Eigen::Vector3d& offset) -> PoseOffset
  {
    return { .position = offset.head<2>(), .yaw = offset.z() };
  }

  // The step of the pose of `estimate` in `map` when its transform was `before` until now.
  auto step_since(const FrameTransform& before, const StateEstimate& estimate) -> Eigen::Vector3d
  {
    const auto& now = estimate.odom_to_map;
    const double turn = std::remainder(now.rotation - before.rotation, 2.0 * std::numbers::pi);
    Eigen::Vector2d moved = now.translation - before.translation;
    if (turn != 0.0) {
      const Eigen::Vector2d in_map{ estimate.state.x, estimate.state.y };
      moved = in_map - before.apply(now.inverse().apply(in_map));
    }
    return { moved.x(), moved.y(), turn };
  }
}// namespace

auto PoseSmoother::update(const StateEstimate& estimate) -> PoseOffset
{
  const double now = estimate.valid_at;
  auto motion = blend_ ? blend_->at(now) : Motion{};
  if (blend_ and now - blend_->started_at >= blend_->duration) { blend_.reset(); }
  const auto before = std::exchange(last_transform_, estimate.odom_to_map);
  if (not before or *before == estimate.odom_to_map) { return offset_of(motion.offset); }

  motion.offset -= step_since(*before, estimate);
  if (motion.offset.head<2>().norm() > params_.largest_offset or std::abs(motion.offset.z()) > params_.largest_turn) {
    blend_.reset();
    return {};
  }
  blend_ = Blend{ .start = motion, .started_at = now, .duration = duration_of(motion, estimate.state.speed) };
  return offset_of(motion.offset);
}

// A quintic from rest to rest over a distance d has a peak acceleration of 5.8·d/T² and a peak rate of 1.9·d/T. One that
// starts with a rate also needs the time to stop that rate. The vehicle follows a heading that turns at a rate ω with a
// lateral acceleration of ω times its speed.
auto PoseSmoother::duration_of(const Motion& motion, double speed) const -> double
{
  const double size = motion.offset.head<2>().norm();
  const double shift =
    std::sqrt(5.8 * size / params_.acceleration) + 2.0 * motion.rate.head<2>().norm() / params_.acceleration;
  const double angle = std::abs(motion.offset.z());
  const double turn = std::max(std::sqrt(5.8 * angle / params_.turn_acceleration),
                        1.9 * angle * std::abs(speed) / params_.acceleration)
                      + 2.0 * std::abs(motion.rate.z()) / params_.turn_acceleration;
  return std::max(shift, turn);
}

void PoseSmoother::reset()
{
  blend_.reset();
  last_transform_.reset();
}

}// namespace control
