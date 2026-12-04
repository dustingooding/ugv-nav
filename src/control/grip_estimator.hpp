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

// The slip of the driven wheels or tracks during one control interval, and the drive [m/s²] that the tires passed.
// - ratio: (wheel speed − ground speed) / speed.
// - ratio_tolerance: comes from the accuracy of the speed sensors and the tire rolling radius.
// - drive_tolerance: small for a drive torque sensor, large for an inferred drive.
// - normal_gravity: the gravity that pushes the tires onto the ground. On a slope it is less than g.
struct TireSlip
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
  // True when a sensor shows that the tires are at their grip limit: the wheels spin or lock, or the vehicle turns much
  // less than the steering asks. This value overrides the accelerations.
  bool saturated{};
  // How far the driven wheels or tracks slipped to pass the drive, when sensed.
  std::optional<TireSlip> slip{};
};

struct GripEstimatorParams
{
  double nominal{ std::numeric_limits<double>::infinity() };// the vehicle's own grip on good ground, μ·g [m/s²]
  double drop_time_constant{ 0.2 };// [s] time constant for a cornering shortfall. A slide lowers the estimate at once.
  double recovery_rate{ 0.05 };// [m/s² per s] the estimate rises to nominal at this rate while no slide occurs
  double shortfall_threshold{ 0.15 };// [m/s²] a shortfall (demanded − delivered) below this value is noise
  // Caution is a second ceiling on the estimate, for ground that the vehicle did not feel yet. It starts at `initial`.
  // While the vehicle drives without a slide, caution rises at `caution_rate`. While the drive uses at least
  // `probe_fraction` of the estimate, caution rises at `probe_rate`. A driver does the same: start gently, then push
  // harder while the ground holds.
  double initial{ std::numeric_limits<double>::infinity() };// [m/s²]
  double probe_rate{ 0.0 };// [m/s² per s]
  double probe_fraction{ 0.75 };
  double caution_rate{ 0.0 };// [m/s² per s]
  // Tire stiffness: force per unit normal load per unit slip ratio. When the vehicle senses the wheel slip, caution
  // follows the brush curve of the tires. At a light drive the slip is proportional to the drive on all ground. Near
  // the grip limit the slip increases more. The extra slip shows the fraction of the grip that the drive uses. When the
  // slip and drive are too uncertain for this, caution rises with time. A value of 0 disables the slip reading.
  double tire_stiffness{ 0.0 };
  double slip_min_drive{ 0.0 };// [m/s²] the smallest drive that the estimator reads for grip

  auto operator==(const GripEstimatorParams&) const -> bool = default;
};

// Estimates the available grip: the radius of the friction circle of the ground below the vehicle. It uses only local
// measurements.
// - A slide (less acceleration than demanded) lowers the estimate to the grip that the slide shows.
// - Grip that the ground delivers raises the estimate at once.
// - At other times the estimate rises slowly to nominal.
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
  // True when the last observation showed that the tires slide.
  [[nodiscard]] auto sliding() const -> bool { return sliding_; }
  [[nodiscard]] auto params() const -> const GripEstimatorParams& { return params_; }

private:
  [[nodiscard]] auto starting_caution() const -> double { return std::min(params_.initial, params_.nominal); }

  GripEstimatorParams params_;
  double evidence_;// the grip that slides showed. It rises slowly to nominal.
  double caution_;// the ceiling for ground that the vehicle did not feel yet
  bool sliding_{};
  bool slip_measured_{};// true after the slip reads the grip. Then caution stops its rise with time.
};

}// namespace control
