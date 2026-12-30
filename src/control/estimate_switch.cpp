#include "control/estimate_switch.hpp"

#include <cmath>

#include "assured_estimate.hpp"

namespace control {

namespace {
  auto to_assured(const std::optional<StateEstimate>& estimate) -> assured::Estimate
  {
    return estimate ? to_assured(*estimate) : assured::Estimate{};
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
  const bool used_backup = uses_backup();
  state_ = assured::estimate_switch_step(state_,
    to_assured(filter),
    to_assured(backup),
    time,
    { .silence = params_.silence, .rest_speed = params_.rest_speed });

  auto chosen = uses_backup() ? backup : filter;
  if (not chosen) { return chosen; }
  if (uses_backup() != used_backup) { join_odom(*chosen); }
  chosen->from_backup = uses_backup();
  chosen->odom_to_map = chosen->odom_to_map.after(producer_odom_.inverse());
  if (state_.gives == 1) { last_ = chosen; }
  return chosen;
}

void EstimateSwitch::reset()
{
  state_ = {};
  last_.reset();
  producer_odom_ = {};
}

void EstimateSwitch::join_odom(const StateEstimate& estimate)
{
  producer_odom_ = pose_in_odom(moved_to(*last_, estimate.valid_at)).after(pose_in_odom(estimate).inverse());
}

}// namespace control
