#include "safety_decisions_reference.hpp"

#include <bit>
#include <cmath>
#include <initializer_list>
#include <optional>

using assured::Estimate;
using assured::EstimateStatuses;
using assured::Freshness;
using assured::MonitorDecision;
using assured::MonitorState;
using assured::StopState;
using assured::SwitchLimits;
using assured::SwitchState;

namespace {
constexpr std::uint64_t aligned{ 1 };
constexpr std::uint64_t dead_reckoning{ 2 };
constexpr std::uint64_t invalid{ 3 };
constexpr double tolerance{ 1.0e-9 };// [s]

auto is_time(double value) -> bool { return std::isfinite(value) and std::abs(value) <= 1.0e12; }

auto bits(double value) -> std::uint64_t { return std::bit_cast<std::uint64_t>(value); }

// The estimate where everything that is not usable is invalid.
auto checked(const Estimate& estimate) -> EstimateStatuses
{
  EstimateStatuses statuses{ .position = invalid, .heading = invalid, .speed = invalid };
  if (estimate.present != 1 or not is_time(estimate.valid_at)) { return statuses; }
  bool placed = true;
  for (const double value : { estimate.x,
         estimate.y,
         estimate.odom_x,
         estimate.odom_y,
         estimate.odom_yaw,
         estimate.x_variance,
         estimate.y_variance,
         estimate.covariance }) {
    placed = placed and std::isfinite(value);
  }
  if (placed and (estimate.statuses.position == aligned or estimate.statuses.position == dead_reckoning)) { statuses.position = estimate.statuses.position; }
  if (std::isfinite(estimate.yaw) and estimate.statuses.heading < invalid) {
    statuses.heading = estimate.statuses.heading;
  }
  if (std::isfinite(estimate.speed) and estimate.statuses.speed < invalid) { statuses.speed = estimate.statuses.speed; }
  return statuses;
}

auto all_usable(const EstimateStatuses& statuses) -> bool
{
  return statuses.position != invalid and statuses.heading != invalid and statuses.speed != invalid;
}

struct Seen
{
  double valid_at{};
  double seen_at{};
};

auto seen(const Freshness& freshness) -> std::optional<Seen>
{
  const Seen times{ .valid_at = std::bit_cast<double>(freshness.valid_at),
    .seen_at = std::bit_cast<double>(freshness.seen_at) };
  if (freshness.seen != 1 or not is_time(times.valid_at) or not is_time(times.seen_at)) { return std::nullopt; }
  return times;
}

auto watch(const Freshness& last, const Estimate& estimate, double now, bool restarts) -> Freshness
{
  if (estimate.present != 1) { return {}; }
  if (not is_time(now) or not is_time(estimate.valid_at)) { return last; }
  const auto before = seen(last);
  if (before and (estimate.valid_at == before->valid_at or (estimate.valid_at < before->valid_at and not restarts))) {
    return last;
  }
  return { .seen = 1, .valid_at = bits(estimate.valid_at), .seen_at = bits(now) };
}

// A state in which a value that has no meaning counts as Park and as latched.
auto sound(StopState state) -> StopState
{
  if (state.latched != 0) {
    state.latched = 1;
    state.gear = 0;
  }
  if (state.gear != 1) { state.gear = 0; }
  return state;
}
}// namespace

auto reference_switch_step(const SwitchState& last,
  const Estimate& filter,
  const Estimate& backup,
  double now,
  const SwitchLimits& limits) -> SwitchState
{
  SwitchState next{ .filter = watch(last.filter, filter, now, last.uses_backup == 1),
    .backup = watch(last.backup, backup, now, last.uses_backup != 1),
    .uses_backup = last.uses_backup == 1 ? std::uint64_t{ 1 } : std::uint64_t{ 0 } };
  const auto filter_seen = seen(next.filter);
  const auto backup_seen = seen(next.backup);
  const bool usable_limits = is_time(limits.silence) and std::isfinite(limits.rest_speed);
  const auto speaks = [&](const std::optional<Seen>& times) {
    return usable_limits and is_time(now) and times and now - times->seen_at < limits.silence - tolerance;
  };
  const auto stands = [&](const Estimate& estimate) {
    return usable_limits and estimate.present == 1 and std::isfinite(estimate.speed)
           and std::abs(estimate.speed) < limits.rest_speed;
  };
  const bool filter_speaks = speaks(filter_seen);
  const bool filter_works = filter_speaks and all_usable(checked(filter));
  const bool filter_goes_back = filter_seen and filter.present == 1 and is_time(filter.valid_at)
                                and filter.valid_at < filter_seen->valid_at;
  const bool outlasts_filter =
    backup_seen
    and (filter_speaks or not filter_seen or filter_goes_back or backup_seen->valid_at > filter_seen->valid_at + 0.5 * limits.silence);
  const bool backup_works = outlasts_filter and speaks(backup_seen)
                            and checked(backup)
                                  == EstimateStatuses{ .position = aligned, .heading = aligned, .speed = aligned };
  const bool backup_tells_speed = speaks(backup_seen) and checked(backup).speed != invalid;
  if (next.uses_backup == 0) {
    if (last.has_given == 1 and not filter_works and backup_works) { next.uses_backup = 1; }
  } else if (filter_works and stands(filter) and (not backup_tells_speed or stands(backup))) {
    next.uses_backup = 0;
  }
  next.gives = all_usable(checked(next.uses_backup == 1 ? backup : filter)) ? 1 : 0;
  next.has_given = last.has_given == 1 or next.gives == 1 ? 1 : 0;
  return next;
}

auto reference_monitor_step(const MonitorState& last, const Estimate& estimate, double now, std::uint64_t stopped)
  -> MonitorDecision
{
  const auto statuses = checked(estimate);
  MonitorDecision decision{ .state = last, .statuses = statuses };
  if (last.has_driven != 1) {
    if (not is_time(now) or statuses.position == invalid) {
      decision.action = 0;
    } else if (statuses.heading == invalid) {
      decision.action = 1;
    } else if (statuses.speed == invalid) {
      decision.action = 2;
    } else {
      decision.action = 3;
      decision.state = { .newest = { .seen = 1, .valid_at = bits(estimate.valid_at), .seen_at = bits(now) },
        .has_driven = 1 };
    }
    return decision;
  }

  decision.state.newest = watch(last.newest, estimate, now, last.is_blind != 0);
  bool lost = not is_time(now) or statuses.heading == invalid or statuses.speed == invalid;
  if (not lost) {
    const auto before = seen(last.newest);
    const auto newest = seen(decision.state.newest);
    lost = (before and now < before->seen_at) or not newest or now - newest->seen_at >= 0.3;
  }
  const bool blind = lost or (last.is_blind != 0 and stopped != 0);
  decision.state.is_blind = blind ? 1 : 0;
  if (blind) {
    decision.action = 5;
  } else {
    decision.action = statuses.position == invalid ? 4 : 3;
  }
  return decision;
}

auto reference_position_lost(bool was_lost, std::uint64_t status, double deviation, double slowing, double most) -> bool
{
  if (status == aligned) { return false; }
  if (status != dead_reckoning) { return true; }
  if (not std::isfinite(deviation) or not std::isfinite(slowing) or not std::isfinite(most)) { return true; }
  return deviation > (was_lost ? slowing : most);
}

auto reference_engage(const StopState& last, std::uint64_t cause) -> StopState
{
  auto next = sound(last);
  if (next.latched == 0) { next.cause = cause; }
  next.latched = 1;
  next.gear = 0;
  return next;
}

auto reference_release(const StopState& last) -> StopState
{
  auto next = sound(last);
  next.latched = 0;
  next.failing = 0;
  return next;
}

auto reference_request_gear(const StopState& last, std::uint64_t gear) -> StopState
{
  auto next = sound(last);
  next.gear = next.latched == 0 and gear == 1 ? 1 : 0;
  return next;
}

auto reference_report_solve(const StopState& last, double measured_at, bool usable, double failure_time) -> StopState
{
  auto next = sound(last);
  if (usable) {
    next.failing = 0;
    return next;
  }
  if (next.failing != 1) { next.failing_since = bits(measured_at); }
  next.failing = 1;
  const double since = std::bit_cast<double>(next.failing_since);
  const bool timed = is_time(since) and is_time(measured_at) and is_time(failure_time);
  if (not timed or measured_at - since >= failure_time - tolerance) {
    constexpr std::uint64_t solver_failures{ 1 };
    next = reference_engage(next, solver_failures);
  }
  return next;
}
