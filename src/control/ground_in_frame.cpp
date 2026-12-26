#include "control/ground_in_frame.hpp"

#include <algorithm>

namespace control {

auto transformed(costmap::Point point, const FrameTransform& frame) -> costmap::Point
{
  const auto moved = frame.apply({ point.x, point.y });
  return { .x = moved.x(), .y = moved.y() };
}

auto transformed(const costmap::Pose& pose, const FrameTransform& frame) -> costmap::Pose
{
  const auto place = transformed(costmap::Point{ .x = pose.x, .y = pose.y }, frame);
  return { .x = place.x, .y = place.y, .yaw = pose.yaw + frame.rotation };
}

auto sample_in_frame(const costmap::GroundSource& source, const FrameTransform& frame, costmap::Point point)
  -> costmap::GroundSample
{
  const auto place = transformed(point, frame);
  auto sample = source(place.x, place.y);
  if (frame.rotation == 0.0) { return sample; }
  if (not sample.grade_east or not sample.grade_north) {
    sample.grade_east.reset();
    sample.grade_north.reset();
    return sample;
  }
  const Eigen::Vector2d grade =
    Eigen::Rotation2Dd{ -frame.rotation } * Eigen::Vector2d{ sample.grade_east->value, sample.grade_north->value };
  const double confidence = std::min(sample.grade_east->confidence, sample.grade_north->confidence);
  sample.grade_east = costmap::Estimate{ .value = grade.x(), .confidence = confidence };
  sample.grade_north = costmap::Estimate{ .value = grade.y(), .confidence = confidence };
  return sample;
}

}// namespace control
