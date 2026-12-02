#include "control/grip_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "control/vehicle_body.hpp"

namespace control {

namespace {
  auto magnitude(const PlanarAcceleration& acceleration) -> double
  {
    return std::hypot(acceleration.longitudinal, acceleration.lateral);
  }

  // How far the ground fell short of what was asked, in whichever direction it fell shortest.
  auto shortfall(const GripObservation& observation) -> double
  {
    const auto& asked = observation.demanded;
    const auto& got = observation.delivered;
    return std::max(std::abs(asked.longitudinal) - std::abs(got.longitudinal), std::abs(asked.lateral) - std::abs(got.lateral));
  }

  auto filter_gain(double elapsed, double time_constant) -> double { return elapsed / (time_constant + elapsed); }

  // How many times the slip a linear tyre would need a brush-model tyre needs, using `used` of its grip: 1 for a light
  // force, rising to 3 at the peak.
  auto slip_excess(double used) -> double
  {
    if (used < 1e-9) { return 1.0; }
    return 3.0 * (1.0 - std::cbrt(1.0 - used)) / used;
  }

  // Fraction of the grip in use that a slip excess shows.
  auto grip_used(double excess) -> double
  {
    if (excess <= 1.0) { return 0.0; }
    if (excess >= 3.0) { return 1.0; }
    double low = 0.0;
    double high = 1.0;
    constexpr int bisections = 50;
    for (int i = 0; i < bisections; ++i) {
      const double middle = 0.5 * (low + high);
      (slip_excess(middle) < excess ? low : high) = middle;
    }
    return 0.5 * (low + high);
  }

  // The grip consistent with a slip reading: from the least to the most its tolerances allow, and the grip the reading
  // itself shows.
  struct GripInterval
  {
    double lower{};
    double upper{ std::numeric_limits<double>::infinity() };
    double likely{};
  };

  // The grip consistent with how far the tyres slipped to pass the drive, within the slip sensing's tolerance. A drive
  // too light to tell the curve's bend from the tolerance says nothing.
  auto slip_evidence(const GripObservation& observation, const GripEstimatorParams& params) -> std::optional<GripInterval>
  {
    if (not observation.slip or params.tyre_stiffness <= 0.0) { return std::nullopt; }
    const double drive = observation.slip->drive;
    const double slip_along_drive = drive > 0.0 ? observation.slip->ratio : -observation.slip->ratio;
    // A slip against the drive is the wheels still catching up with a change of drive: no reading. Nor while the tyres
    // corner harder than they drive: their slip across the heading, which is not sensed, may then be what takes the
    // grip (a sideways slide), and the slip along it cannot show how much.
    if (std::abs(drive) < params.slip_min_drive or slip_along_drive <= 0.0) { return std::nullopt; }
    if (std::abs(observation.delivered.lateral) > std::abs(drive)) { return std::nullopt; }
    // Slip a linear tyre would need for the drive, which is itself known only to within its tolerance.
    const auto linear_slip = [&](double tyre_drive) {
      return std::max(tyre_drive, 1e-9) / (standard_gravity * params.tyre_stiffness);
    };
    const double lightest = std::abs(drive) - observation.slip->drive_tolerance;
    const double heaviest = std::abs(drive) + observation.slip->drive_tolerance;
    const double most_used = grip_used((slip_along_drive + observation.slip->ratio_tolerance) / linear_slip(lightest));
    const double least_used = grip_used((slip_along_drive - observation.slip->ratio_tolerance) / linear_slip(heaviest));
    const double likely_used = grip_used(slip_along_drive / linear_slip(std::abs(drive)));
    const double force = std::hypot(drive, observation.delivered.lateral);
    GripInterval interval;
    interval.lower = force / std::max(most_used, 1e-9);
    if (least_used > 0.0) { interval.upper = force / least_used; }
    interval.likely = likely_used > 0.0 ? std::clamp(force / likely_used, interval.lower, interval.upper) : interval.upper;
    return interval;
  }
}// namespace

void GripEstimator::update(const GripObservation& observation, double elapsed)
{
  if (elapsed <= 0.0 or not std::isfinite(params_.nominal)) { return; }
  const double delivered = magnitude(observation.delivered);
  const bool sliding = observation.saturated or shortfall(observation) > params_.shortfall_threshold;
  sliding_ = sliding;
  const double estimated = estimate();
  if (sliding and delivered < estimated) {
    // A slide the sensors confirm puts the tyres at their grip: what they delivered is it. A shortfall alone is noisier
    // evidence, filtered in.
    const double gain = observation.saturated ? 1.0 : filter_gain(elapsed, params_.drop_time_constant);
    evidence_ = estimated + gain * (delivered - estimated);
  } else {
    evidence_ += params_.recovery_rate * elapsed;
    if (not sliding) { evidence_ = std::max(evidence_, delivered); }
  }
  if (not sliding) {
    const bool probing = delivered >= params_.probe_fraction * estimated;
    // Once the slip has read the grip, neither time nor using most of it shows more: only what is delivered, or the
    // slip read again.
    const double creep_rate = slip_measured_ ? 0.0 : (probing ? params_.probe_rate : params_.caution_rate);
    caution_ = std::max(caution_ + creep_rate * elapsed, delivered);
    // A tyre surely bending over its curve shows how near its grip it is: caution takes the grip the slip reads, and
    // so does the evidence, which a slide may have left at the lower grip of sliding tyres. One that may be slipping
    // only in proportion to its drive shows only that there is at least the least it allows.
    if (const auto interval = slip_evidence(observation, params_)) {
      const bool bending = std::isfinite(interval->upper);
      caution_ = bending ? std::max(interval->likely, delivered) : std::max(caution_, interval->lower);
      if (bending) { evidence_ = std::max(evidence_, interval->likely); }
      slip_measured_ = slip_measured_ or bending;
    }
  }
  evidence_ = std::min(evidence_, params_.nominal);
  caution_ = std::min(caution_, params_.nominal);
}

}// namespace control
