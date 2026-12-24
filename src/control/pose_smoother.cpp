#include "control/pose_smoother.hpp"

#include <algorithm>
#include <cmath>

namespace control {

// The quintic from the motion at the start to rest at zero after `duration`.
auto PoseSmoother::Blend::at(double time) const -> Motion
{
  const double t = time - started_at;
  if (t >= duration) { return {}; }
  const double d = duration;
  const auto& [offset, rate, acceleration] = start;
  const Eigen::Vector2d half = 0.5 * acceleration;
  const Eigen::Vector2d c3 = -(10.0 * offset + 6.0 * d * rate + 3.0 * d * d * half) / std::pow(d, 3);
  const Eigen::Vector2d c4 = (15.0 * offset + 8.0 * d * rate + 3.0 * d * d * half) / std::pow(d, 4);
  const Eigen::Vector2d c5 = -(6.0 * offset + 3.0 * d * rate + d * d * half) / std::pow(d, 5);
  return { .offset = offset + t * (rate + t * (half + t * (c3 + t * (c4 + t * c5)))),
    .rate = rate + t * (2.0 * half + t * (3.0 * c3 + t * (4.0 * c4 + t * 5.0 * c5))),
    .acceleration = 2.0 * half + t * (6.0 * c3 + t * (12.0 * c4 + t * 20.0 * c5)) };
}

auto PoseSmoother::update(const StateEstimate& estimate) -> Eigen::Vector2d
{
  const double now = estimate.valid_at;
  auto motion = blend_ ? blend_->at(now) : Motion{};
  if (blend_ and now - blend_->started_at >= blend_->duration) { blend_.reset(); }
  const Eigen::Vector2d step = estimate.position_steps - last_steps_.value_or(estimate.position_steps);
  last_steps_ = estimate.position_steps;
  if (step.isZero(0.0)) { return motion.offset; }

  motion.offset -= step;
  const double size = motion.offset.norm();
  if (size > params_.largest_offset) {
    blend_.reset();
    return Eigen::Vector2d::Zero();
  }
  // A quintic from rest to rest over a distance d has a peak acceleration of 5.8·d/T². One that starts with a rate also
  // needs the time to stop that rate.
  const double duration =
    std::sqrt(5.8 * size / params_.acceleration) + 2.0 * motion.rate.norm() / params_.acceleration;
  blend_ = Blend{ .start = motion, .started_at = now, .duration = duration };
  return motion.offset;
}

void PoseSmoother::reset()
{
  blend_.reset();
  last_steps_.reset();
}

}// namespace control
