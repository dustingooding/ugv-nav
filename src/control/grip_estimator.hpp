#pragma once

#include <algorithm>
#include <limits>
#include <optional>

#include "control/vehicle_body.hpp"

namespace control {

// Acceleration in the vehicle's frame of travel [m/s²].
struct PlanarAcceleration
{
  double longitudinal{};
  double lateral{};
};

// Slip ratio of the driven wheels or tracks (wheel minus ground speed, over the speed), and the drive [m/s²] the tyres
// passed meanwhile, each known to within its tolerance: the ratio's from the speed sensors' accuracy and the tyres'
// rolling radius, the drive's tight from a drive torque sensor, loose when inferred. The tyres' stiffness passes force
// in proportion to the gravity pressing them onto the ground, less than all of it on a slope.
struct TyreSlip
{
  double ratio{};
  double ratio_tolerance{};
  double drive{};
  double drive_tolerance{};// [m/s²]
  double normal_gravity{ standard_gravity };// [m/s²]
};

// What the controller asked of the ground over one control interval, and what it measurably got.
struct GripObservation
{
  PlanarAcceleration demanded;
  PlanarAcceleration delivered;
  // A sensor shows the tyres at their grip whatever the accelerations say: wheels spinning or locked, or the heading
  // turning well short of what the steering asks.
  bool saturated{};
  // How far the driven wheels or tracks slipped to pass the drive, when sensed.
  std::optional<TyreSlip> slip{};
};

struct GripEstimatorParams
{
  double nominal{ std::numeric_limits<double>::infinity() };// the vehicle's own grip on good ground, μ·g [m/s²]
  double drop_time_constant{ 0.2 };// how fast a cornering shortfall lowers the estimate [s]; a confirmed slide does at once
  double recovery_rate{ 0.05 };// how fast the estimate drifts back up to nominal without a slide [m/s² per s]
  double shortfall_threshold{ 0.15 };// demanded minus delivered [m/s²] below which a shortfall is noise
  // Caution on ground not yet felt, a ceiling on the estimate apart from what slides have shown: it starts at the
  // initial grip and wears off at the caution rate while the vehicle drives without sliding, or at the probe rate while
  // it uses at least the probe fraction of the estimate, as a driver pulls away gently and pushes harder as the ground
  // holds.
  double initial{ std::numeric_limits<double>::infinity() };// [m/s²]
  double probe_rate{ 0.0 };// [m/s² per s]
  double probe_fraction{ 0.75 };
  double caution_rate{ 0.0 };// [m/s² per s]
  // With the wheels' slip sensed, caution also follows the tyres' brush curve: a tyre of this stiffness (force per
  // unit normal load per unit slip ratio) slips in proportion to a light drive on any ground, and more as the drive
  // nears the grip, so how far past the proportion it slips shows how much of the grip the drive used. Where the slip
  // and drive are too uncertain to tell, caution wears off with time as without them. Unset (0), the slip is not used.
  double tyre_stiffness{ 0.0 };
  double slip_min_drive{ 0.0 };// [m/s²] lighter drives are not read for grip

  auto operator==(const GripEstimatorParams&) const -> bool = default;
};

// Estimate of the grip available: the radius of the friction circle the ground currently offers. Local
// measurements only: it learns the grip when the vehicle gets measurably less acceleration than it asked for (a
// slide), rises at once to any grip it sees the ground deliver, and otherwise drifts slowly back toward nominal.
class GripEstimator
{
public:
  explicit GripEstimator(GripEstimatorParams params)
    : params_{ params }, evidence_{ params.nominal }, caution_{ starting_caution() }
  {}

  void update(const GripObservation& observation, double elapsed);
  void reset()
  {
    evidence_ = params_.nominal;
    caution_ = starting_caution();
    sliding_ = false;
    slip_measured_ = false;
  }
  [[nodiscard]] auto estimate() const -> double { return std::min(evidence_, caution_); }
  // The last observation showed the tyres sliding.
  [[nodiscard]] auto sliding() const -> bool { return sliding_; }
  [[nodiscard]] auto params() const -> const GripEstimatorParams& { return params_; }

private:
  [[nodiscard]] auto starting_caution() const -> double { return std::min(params_.initial, params_.nominal); }

  GripEstimatorParams params_;
  double evidence_;// the grip the slides felt have shown, recovering slowly toward nominal
  double caution_;// the ceiling caution sets on ground not yet felt
  bool sliding_{};
  bool slip_measured_{};// the tyres' slip has read the grip: time alone no longer wears caution off
};

}// namespace control
