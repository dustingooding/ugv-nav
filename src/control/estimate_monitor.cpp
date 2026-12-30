#include "control/estimate_monitor.hpp"

#include "assured_estimate.hpp"

namespace control {

auto EstimateMonitor::check(const StateEstimate& estimate, double time, bool emergency_stopped) -> EstimateDecision
{
  const auto decision = assured::estimate_monitor_step(
    state_, to_assured(estimate), time, emergency_stopped ? std::uint64_t{ 1 } : std::uint64_t{ 0 });
  state_ = decision.state;
  return { .action = static_cast<EstimateAction>(decision.action),
    .statuses = { .position = static_cast<EstimateStatus>(decision.statuses.position),
      .heading = static_cast<EstimateStatus>(decision.statuses.heading),
      .speed = static_cast<EstimateStatus>(decision.statuses.speed) } };
}

auto is_position_lost(bool was_lost, EstimateStatus position, double deviation, const PositionLossLimits& limits) -> bool
{
  return assured::position_lost(
    was_lost, static_cast<std::uint64_t>(position), deviation, limits.slowing, limits.most);
}

}// namespace control
