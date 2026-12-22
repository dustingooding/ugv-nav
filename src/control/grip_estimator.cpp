#include "control/grip_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>


namespace control {

namespace {
  auto magnitude(const PlanarAcceleration& acceleration) -> double
  {
    return std::hypot(acceleration.longitudinal, acceleration.lateral);
  }

  // The shortfall of the delivered acceleration from the demanded acceleration. Uses the larger of the longitudinal and
  // lateral shortfalls.
  auto shortfall(const GripObservation& observation) -> double
  {
    const auto& asked = observation.demanded;
    const auto& got = observation.delivered;
    return std::max(std::abs(asked.longitudinal) - std::abs(got.longitudinal), std::abs(asked.lateral) - std::abs(got.lateral));
  }

  auto filter_gain(double elapsed, double time_constant) -> double { return elapsed / (time_constant + elapsed); }

  // The ratio of brush-model slip to linear-tire slip at the same force, when the force uses the fraction `used` of the
  // grip. The ratio is 1 at a light force and 3 at the peak.
  auto slip_excess(double used) -> double
  {
    if (used < 1e-9) { return 1.0; }
    return 3.0 * (1.0 - std::cbrt(1.0 - used)) / used;
  }

  // The fraction of the grip in use for a given slip excess. This is the inverse of slip_excess.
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

  // The range of grip that agrees with a slip reading and its tolerances, and the grip that the reading shows.
  struct GripInterval
  {
    double lower{};
    double upper{ std::numeric_limits<double>::infinity() };
    double likely{};
  };

  // The grip that agrees with the tire slip for the drive, within the slip tolerance. Returns nothing when the drive is
  // too light to show the bend of the curve.
  auto slip_evidence(const GripObservation& observation, const GripEstimatorParams& params) -> std::optional<GripInterval>
  {
    if (not observation.slip or params.tire_stiffness <= 0.0) { return std::nullopt; }
    const double drive = observation.slip->drive;
    const double slip_along_drive = drive > 0.0 ? observation.slip->ratio : -observation.slip->ratio;
    // No reading in these conditions:
    // - The slip is opposite to the drive. The wheels still follow a change of drive.
    // - The tires corner harder than they drive. Then the lateral slip, which no sensor reads, can use the grip.
    if (std::abs(drive) < params.slip_min_drive or slip_along_drive <= 0.0) { return std::nullopt; }
    if (std::abs(observation.delivered.lateral) > std::abs(drive)) { return std::nullopt; }
    // The slip of a linear tire for a drive. The drive has a tolerance, so the caller gives the lightest or heaviest.
    const auto linear_slip = [&](double tire_drive) {
      return std::max(tire_drive, 1e-9) / (observation.slip->normal_gravity * params.tire_stiffness);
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

auto GripEstimator::read_grip(const GripObservation& observation, double delivered, bool sliding) const
  -> std::optional<GripReading>
{
  const double tolerance = observation.acceleration_tolerance;
  if (sliding) {
    double value = delivered;
    double range = 0.0;
    if (observation.delivered_unlimited) {
      const double unlimited = magnitude(*observation.delivered_unlimited);
      value = 0.5 * (delivered + unlimited);
      range = std::abs(unlimited - delivered) / std::sqrt(12.0);
    }
    const double model = params_.sliding_tolerance * value;
    return GripReading{ .value = value, .tolerance = std::hypot(tolerance, range, model), .least = false };
  }
  double least = delivered;
  if (const auto interval = slip_evidence(observation, params_)) {
    if (std::isfinite(interval->upper)) {
      const double spread = 0.25 * (interval->upper - interval->lower);
      return GripReading{ .value = std::max(interval->likely, delivered),
        .tolerance = std::hypot(tolerance, spread),
        .least = false };
    }
    least = std::max(least, interval->lower);
  }
  if (least <= 0.0) { return std::nullopt; }
  return GripReading{ .value = least, .tolerance = tolerance, .least = true };
}

auto GripEstimator::filtered(const TireSlip& slip, double elapsed) -> TireSlip
{
  const double noise_variance = slip.ratio_deviation * slip.ratio_deviation;
  if (noise_variance <= 0.0) {
    slip_filter_ = SlipFilter{ .ratio = slip.ratio, .drive = slip.drive, .variance = 0.0 };
  } else if (not slip_filter_) {
    slip_filter_ = SlipFilter{ .ratio = slip.ratio, .drive = slip.drive, .variance = noise_variance };
  } else if (not slip.repeat) {
    auto& state = *slip_filter_;
    const double predicted = state.variance + params_.slip_change_deviation * params_.slip_change_deviation * elapsed;
    const double gain = predicted / (predicted + noise_variance);
    state.ratio += gain * (slip.ratio - state.ratio);
    state.drive += gain * (slip.drive - state.drive);
    state.variance = (1.0 - gain) * predicted;
  }
  auto result = slip;
  result.ratio = slip_filter_->ratio;
  result.drive = slip_filter_->drive;
  result.ratio_tolerance += params_.noise_deviations * std::sqrt(slip_filter_->variance);
  return result;
}

void GripEstimator::update(const GripObservation& unfiltered, double elapsed)
{
  reading_.reset();
  if (elapsed <= 0.0 or not std::isfinite(params_.nominal)) { return; }
  auto observation = unfiltered;
  if (unfiltered.slip) {
    observation.slip = filtered(*unfiltered.slip, elapsed);
  } else {
    slip_filter_.reset();
  }
  const double delivered = magnitude(observation.delivered);
  const double noise =
    std::max(params_.shortfall_threshold, params_.noise_deviations * observation.shortfall_tolerance);
  const bool sliding = observation.saturated or shortfall(observation) > noise;
  sliding_ = sliding;
  reading_ = read_grip(observation, delivered, sliding);
  const double estimated = estimate();
  if (sliding and delivered < estimated) {
    // A slide that a sensor confirms puts the tires at their grip, so the delivered acceleration is the grip. A
    // shortfall alone is noisier, so a filter applies it.
    const double gain = observation.saturated ? 1.0 : filter_gain(elapsed, params_.drop_time_constant);
    evidence_ = estimated + gain * (delivered - estimated);
  } else {
    evidence_ += params_.recovery_rate * elapsed;
    if (not sliding) { evidence_ = std::max(evidence_, delivered); }
  }
  if (not sliding) {
    const bool probing = delivered >= params_.probe_fraction * estimated;
    // After the slip reads the grip, caution changes only with the delivered acceleration or a new slip reading.
    const double creep_rate = slip_measured_ ? 0.0 : (probing ? params_.probe_rate : params_.caution_rate);
    caution_ = std::max(caution_ + creep_rate * elapsed, delivered);
    // A tire that is certainly on the bend of its curve shows its grip. Caution and evidence both take that grip.
    // Evidence takes it because a slide can leave evidence at the lower grip of a sliding tire. A tire that can still
    // be on the linear part of its curve shows only a lower limit on the grip.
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
