#pragma once

#include "control/frame_transform.hpp"
#include "costmap/costmap.hpp"
#include "costmap/ground_map.hpp"

namespace control {

auto transformed(costmap::Point point, const FrameTransform& frame) -> costmap::Point;
auto transformed(const costmap::Pose& pose, const FrameTransform& frame) -> costmap::Pose;

// What `source` knows of the ground at `point`. The source is in one frame, and the point and the sample are in another,
// which lies at `frame` in that of the source. In a frame that is turned, the grades need both grades of the source, and
// have the confidence of the less certain one.
auto sample_in_frame(const costmap::GroundSource& source, const FrameTransform& frame, costmap::Point point)
  -> costmap::GroundSample;

}// namespace control
