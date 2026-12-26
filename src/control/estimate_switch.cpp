#include "control/estimate_switch.hpp"

#include <cmath>

namespace control {

namespace {
  // Whether the control side can drive on the estimate.
  auto is_usable(const StateEstimate& estimate) -> bool
  {
    const auto& [position, heading, speed] = estimate.status;
    return position != EstimateStatus::invalid and heading != EstimateStatus::invalid
           and speed != EstimateStatus::invalid;
  }

  auto is_aligned(const StateEstimate& estimate) -> bool
  {
    return estimate.status.position == EstimateStatus::aligned and estimate.status.heading == EstimateStatus::aligned
           and estimate.status.speed == EstimateStatus::aligned;
  }

  // The pose of the vehicle in the `odom` of the estimate.
  auto pose_in_odom(const StateEstimate& estimate) -> FrameTransform
  {
    const FrameTransform pose{ .translation = { estimate.state.x, estimate.state.y }, .rotation = estimate.state.yaw };
    return estimate.odom_to_map.inverse().after(pose);
  }

  // The estimate carried on along its heading to `time`.
  auto moved_to(StateEstimate estimate, double time) -> StateEstimate
  {
    const double distance = estimate.state.speed * (time - estimate.valid_at);
    estimate.state.x += distance * std::cos(estimate.state.yaw);
    estimate.state.y += distance * std::sin(estimate.state.yaw);
    estimate.valid_at = time;
    return estimate;
  }
}// namespace

auto EstimateSwitch::choose(const std::optional<StateEstimate>& filter,
  const std::optional<StateEstimate>& backup,
  double time) -> std::optional<StateEstimate>
{
  watch(filter_, filter, time);
  watch(backup_, backup, time);
  const bool filter_speaks = filter and speaks(filter_, time);
  const bool filter_works = filter_speaks and is_usable(*filter);
  // The estimates of the backup can arrive later. When both fall silent together, the last ones still come in.
  const bool outlasts_filter =
    backup and (filter_speaks or not filter or backup->valid_at > filter->valid_at + 0.5 * params_.silence);
  const bool backup_works = outlasts_filter and speaks(backup_, time) and is_aligned(*backup);
  // Before the first usable estimate the filter starts. That is no failure.
  if (not uses_backup_ and last_ and not filter_works and backup_works) {
    uses_backup_ = true;
    join_odom(*backup);
  } else if (uses_backup_ and filter_works and stands(*filter) and backup and stands(*backup)) {
    uses_backup_ = false;
    join_odom(*filter);
  }

  auto chosen = uses_backup_ ? backup : filter;
  if (not chosen) { return chosen; }
  chosen->from_backup = uses_backup_;
  chosen->odom_to_map = chosen->odom_to_map.after(producer_odom_.inverse());
  if (is_usable(*chosen)) { last_ = chosen; }
  return chosen;
}

void EstimateSwitch::reset()
{
  filter_.reset();
  backup_.reset();
  last_.reset();
  producer_odom_ = {};
  uses_backup_ = false;
}

void EstimateSwitch::watch(std::optional<Freshness>& freshness,
  const std::optional<StateEstimate>& estimate,
  double time) const
{
  if (not estimate) {
    freshness.reset();
  } else if (not freshness or estimate->valid_at != freshness->valid_at) {
    freshness = Freshness{ .valid_at = estimate->valid_at, .seen_at = time };
  }
}

auto EstimateSwitch::speaks(const std::optional<Freshness>& freshness, double time) const -> bool
{
  constexpr double tolerance{ 1e-9 };
  return freshness and time - freshness->seen_at < params_.silence - tolerance;
}

auto EstimateSwitch::stands(const StateEstimate& estimate) const -> bool
{
  return std::abs(estimate.state.speed) < params_.rest_speed;
}

void EstimateSwitch::join_odom(const StateEstimate& estimate)
{
  producer_odom_ = pose_in_odom(moved_to(*last_, estimate.valid_at)).after(pose_in_odom(estimate).inverse());
}

}// namespace control
