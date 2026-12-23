#include "sim/body_motion.hpp"

namespace sim {

auto turn_between(const Eigen::Matrix3d& from, const Eigen::Matrix3d& to) -> Eigen::Vector3d
{
  const Eigen::AngleAxisd turn{ Eigen::Matrix3d{ from.transpose() * to } };
  return turn.angle() * turn.axis();
}

auto BodyMotionTracker::update(const control::VehicleState& state,
  double lateral_velocity,
  const ContactFrame& ground,
  double height,
  const BodyTilt& tilt,
  double time) -> BodyMotion
{
  Eigen::Matrix3d ground_axes;
  ground_axes << ground.forward, ground.left, ground.normal;
  BodyMotion motion{ .time = time };
  motion.pose.linear() = ground_axes
                         * (Eigen::AngleAxisd(tilt.pitch, Eigen::Vector3d::UnitY())
                            * Eigen::AngleAxisd(tilt.roll, Eigen::Vector3d::UnitX()))
                             .toRotationMatrix();
  motion.pose.translation() = Eigen::Vector3d{ state.x, state.y, height };
  motion.velocity = state.speed * ground.forward + lateral_velocity * ground.left;
  if (last_ and time > last_->time) {
    motion.angular_rate = turn_between(last_->pose.linear(), motion.pose.linear()) / (time - last_->time);
  }
  last_ = motion;
  return motion;
}

}// namespace sim
