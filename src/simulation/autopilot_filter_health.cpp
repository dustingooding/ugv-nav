#include "sim/autopilot_filter_health.hpp"

#include <algorithm>
#include <numbers>

namespace sim {

namespace {
  // The accuracy that a multi-band RTK receiver states at best.
  constexpr double least_position_accuracy{ 0.014 };// [m]
  constexpr double least_speed_accuracy{ 0.05 };// [m/s]
  // The yaw innovation at the gate of EKF3: EK3_YAW_I_GATE (3) deviations of EK3_YAW_M_NSE's order.
  constexpr double yaw_at_gate{ 3.0 * 0.05 };// [rad]
  // EKF3: posRetryTimeNoVel_ms and tiltDriftTimeMax_ms.
  constexpr double position_times_out{ 7.0 };// [s]
  constexpr double aiding_ends{ 15.0 };// [s]
}// namespace

auto AutopilotFilterHealth::add_fault(const GnssFault& fault) -> bool
{
  if (fault.kind != GnssFaultKind::outage) { return false; }
  outages_.push_back(fault);
  return true;
}

auto AutopilotFilterHealth::at(double time, const AutopilotSolutionNoise& noise) const -> Report
{
  double fix_time = time;
  for (const auto& outage : outages_) {
    if (time >= outage.start and time < outage.end) { fix_time = std::min(fix_time, outage.start); }
  }
  const double age = time - fix_time;
  const bool has_fix = age <= 0.0;
  Report report;
  report.fix_time = fix_time;
  report.gnss.fix = has_fix ? GPS_FIX_TYPE_RTK_FIXED : GPS_FIX_TYPE_NO_FIX;
  if (has_fix) {
    // The accuracy of a receiver is that of the horizontal distance, not of one axis.
    report.gnss.position_deviation = std::max(least_position_accuracy, std::numbers::sqrt2 * noise.position);
    report.gnss.speed_deviation = std::max(least_speed_accuracy, noise.speed);
  }
  report.filter = { .compass_ratio = noise.yaw / yaw_at_gate,
    .attitude_good = true,
    .velocity_good = age < position_times_out,
    .position_good = age < position_times_out,
    .constant_position = age >= aiding_ends };
  return report;
}

}// namespace sim
