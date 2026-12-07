#include "control/impasse_monitor.hpp"

#include <algorithm>

namespace control {

namespace {
  auto evidence_of(ImpasseEvidenceKind kind, const ImpasseObservation& observation) -> ImpasseEvidence
  {
    return { .kind = kind,
      .time = observation.time,
      .traveled = observation.traveled,
      .cross_track = observation.cross_track,
      .grade = observation.grade,
      .learned_grip = observation.learned_grip,
      .learned_resistance = observation.learned_resistance };
  }
}// namespace

auto ImpasseMonitor::observe(const ImpasseObservation& observation) -> std::optional<ImpasseEvidence>
{
  auto stall = observe_stall(observation);
  auto slide = observe_slide(observation);
  return stall ? stall : slide;
}

void ImpasseMonitor::reset()
{
  stall_anchor_.reset();
  stall_reported_ = false;
  least_cross_track_.reset();
  slide_reported_ = false;
}

auto ImpasseMonitor::observe_stall(const ImpasseObservation& observation) -> std::optional<ImpasseEvidence>
{
  const bool asked_to_move = observation.asked_speed >= params_.least_asked_speed;
  const bool progressed =
    stall_anchor_ and observation.traveled - stall_anchor_->traveled >= params_.stall_distance;
  if (not asked_to_move or not stall_anchor_ or progressed) {
    stall_anchor_ = observation;
    if (progressed) { stall_reported_ = false; }
    return std::nullopt;
  }
  if (stall_reported_ or observation.time - stall_anchor_->time < params_.stall_time) { return std::nullopt; }
  stall_reported_ = true;
  return evidence_of(ImpasseEvidenceKind::stall, observation);
}

auto ImpasseMonitor::observe_slide(const ImpasseObservation& observation) -> std::optional<ImpasseEvidence>
{
  if (not observation.at_speed_floor) {
    least_cross_track_.reset();
    slide_reported_ = false;
    return std::nullopt;
  }
  least_cross_track_ = std::min(least_cross_track_.value_or(observation.cross_track), observation.cross_track);
  if (slide_reported_ or observation.cross_track - *least_cross_track_ < params_.slide_growth) { return std::nullopt; }
  slide_reported_ = true;
  return evidence_of(ImpasseEvidenceKind::slide_off, observation);
}

}// namespace control
