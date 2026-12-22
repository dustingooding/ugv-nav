#include "control/ground_recorder.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace control {

void GroundRecorder::observe(const costmap::Pose& pose,
  double position_deviation,
  const std::optional<GripReading>& grip,
  const std::optional<ResistanceReading>& resistance)
{
  if (last_pose_) {
    const double step = std::hypot(pose.x - last_pose_->x, pose.y - last_pose_->y);
    if (step >= params_.jump) {
      reset();
    } else {
      driven_ += step;
      if (driven_ >= params_.stretch) { end_stretch(); }
    }
  }
  last_pose_ = pose;
  if (grip and std::isfinite(params_.nominal_grip) and params_.nominal_grip > 0.0) {
    const auto reading = reading_of(pose,
      position_deviation,
      costmap::GroundProperty::grip,
      grip->value / params_.nominal_grip,
      grip->tolerance / params_.nominal_grip,
      grip->least);
    auto& kept = grip->least ? least_grip_ : measured_grip_;
    const bool better = not kept or (grip->least ? reading.value > kept->value : reading.tolerance < kept->tolerance);
    if (better) { kept = reading; }
  }
  if (resistance and params_.rolling_load > 0.0) {
    const auto reading = reading_of(pose,
      position_deviation,
      costmap::GroundProperty::drag,
      std::max(0.0, 1.0 + resistance->value / params_.rolling_load),
      resistance->tolerance / params_.rolling_load,
      false);
    if (not drag_ or reading.tolerance < drag_->tolerance) { drag_ = reading; }
  }
}

auto GroundRecorder::take() -> std::vector<costmap::GroundReading> { return std::exchange(finished_, {}); }

void GroundRecorder::reset()
{
  measured_grip_.reset();
  least_grip_.reset();
  drag_.reset();
  driven_ = 0.0;
  last_pose_.reset();
  sequence_ += 2;
}

void GroundRecorder::end_stretch()
{
  for (auto* kept : { &measured_grip_, &least_grip_, &drag_ }) {
    if (*kept) {
      (*kept)->sequence = sequence_;
      finished_.push_back(**kept);
      kept->reset();
    }
  }
  ++sequence_;
  driven_ = 0.0;
}

auto GroundRecorder::reading_of(const costmap::Pose& pose,
  double position_deviation,
  costmap::GroundProperty property,
  double value,
  double tolerance,
  bool least) const -> costmap::GroundReading
{
  return { .sequence = sequence_,
    .pose = pose,
    .position_tolerance = std::max(params_.position_tolerance, position_deviation),
    .property = property,
    .value = value,
    .tolerance = tolerance,
    .least = least };
}

}// namespace control
