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

// The slip of the driven wheels or sides during one control interval, and the drive [m/s²] that the tires passed.
// - ratio: (wheel speed − ground speed) / speed.
// - ratio_tolerance: the bound that does not average out: the tire rolling radius and the declared speed tolerance.
// - ratio_deviation: the standard deviation of the white noise of the ratio, from the noise that the speed readings
//   state. Samples average it out (see GripEstimatorParams::slip_change_deviation).
// - drive_tolerance: small for a drive torque sensor, large for an inferred drive.
// - normal_gravity: the gravity that pushes the tires onto the ground. On a slope it is less than g.
struct TireSlip
{
  double ratio{};
  double ratio_tolerance{};
  double ratio_deviation{};
  double drive{};
  double drive_tolerance{};// [m/s²]
  double normal_gravity{ standard_gravity };// [m/s²]
  // True when the ground speed of the reading is the one of the last reading: the estimate is no newer. The slip
  // filter counts a reading once (see GripEstimatorParams::slip_change_deviation).
  bool repeat{};
};

// What the vehicle asked of the ground over one control interval, and what it measurably got.
struct GripObservation
{
  PlanarAcceleration demanded;
  PlanarAcceleration delivered;
  // True when a sensor shows that the tires are at their grip limit: the wheels spin or lock, or the vehicle turns much
  // less than the steering asks. This value overrides the accelerations.
  bool saturated{};
  // The vehicle stands, so it proves no grip (see GripEstimatorParams::longest_rest).
  bool at_rest{};
  // How far the driven wheels or sides slipped to pass the drive, when sensed.
  std::optional<TireSlip> slip{};
  // [m/s²] The standard deviation of the delivered acceleration: from the accelerometer and from the attitude that
  // takes gravity out of it.
  double acceleration_tolerance{};
  // [m/s²] The standard deviation of the shortfall (demanded − delivered) from the noise of the sensors that give
  // both. Zero when the sensors state no noise.
  double shortfall_tolerance{};
  // The delivered acceleration as the IMU shows it, when `delivered` is limited to the command. The tire force then
  // lies between the two. Only the reading uses it (see GripEstimator::reading).
  std::optional<PlanarAcceleration> delivered_unlimited{};
};

// What one observation measured of the grip of the ground under the vehicle [m/s²], with its standard deviation.
// least: the ground has at least this grip, and maybe more.
struct GripReading
{
  double value{};
  double tolerance{};
  bool least{};

  auto operator==(const GripReading&) const -> bool = default;
};

// How much the vehicle needs its brakes.
enum class BrakingNeed
{
  planned,// the plan holds
  more,// the vehicle outruns its plan
  urgent// an urgent stop
};

struct GripEstimatorParams
{
  double nominal{ std::numeric_limits<double>::infinity() };// the vehicle's own grip on good ground, μ·g [m/s²]
  double drop_time_constant{ 0.2 };// [s] time constant for a cornering shortfall. A slide lowers the estimate at once.
  double recovery_rate{ 0.05 };// [m/s² per s] the estimate rises to nominal at this rate while no slide occurs
  double shortfall_threshold{ 0.15 };// [m/s²] a shortfall (demanded − delivered) below this value is noise
  // A shortfall or a slip within this many of its standard deviations is noise (see
  // GripObservation::shortfall_tolerance and TireSlip::ratio_deviation).
  double noise_deviations{ 3.0 };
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
  // [1/√s] How fast the true slip ratio can change: the standard deviation of its change over one second. The estimator
  // filters noisy slip samples (a scalar Kalman filter, with the stated ratio deviation as the measurement noise), and
  // the drive with the same gain. Samples that state no noise pass unfiltered.
  double slip_change_deviation{ 0.005 };
  // A slide puts the tires past their peak, where they give less than their grip. This is the standard deviation that
  // this adds to the reading of a slide, as a fraction of the delivered acceleration.
  double sliding_tolerance{ 0.15 };
  // The proven grip is the most acceleration that the ground delivered, or what a later slide that a sensor confirms
  // delivered. With time, the estimate of a vehicle that moves rises to at most `headroom` times this grip, and before
  // the first slide to at least `ceiling_before_slide`. Thus it does not rise far past the grip of slick ground that the
  // vehicle never tried. The plan uses only a part of the estimate (MpcConfig::grip_margin), so the estimate can rise
  // only when headroom times that part is above 1.
  double headroom{ std::numeric_limits<double>::infinity() };
  double ceiling_before_slide{ 0.0 };// [m/s²]
  // [s] After this time at rest, the estimate rises past the headroom: a plan that holds the vehicle on a low estimate
  // can then try the ground again.
  double longest_rest{ 5.0 };
  // Until the tires slide in an urgent stop, the estimate is at least this many times the proven grip, so the vehicle
  // brakes harder until it finds the limit. Zero: an urgent stop is as any other braking.
  double urgent_headroom{ 0.0 };
  // [m/s² per s] The least rate at which the estimate rises to the proven grip while the tires do not slide. With a
  // headroom, a vehicle that outruns its plan rises at this rate to the headroom, so that it can brake harder.
  double regain_rate{ 0.0 };
  // Tires past their peak grip again only when the force of the wheels falls well below what the slide delivers. A
  // slide that a sensor confirms sets the estimate to this fraction of the delivered acceleration.
  double slide_fraction{ 1.0 };
  // [m/s²] A slide that a sensor confirms leaves the estimate at least this high. No ground that a vehicle drives on has
  // less, and a vehicle that believes in less can neither steer nor brake. A safety floor: tuning must not lower it.
  double least_grip{ 0.3 };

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
  // Call it when cycles are left out, or when the direction of travel changes. The next slip reading then starts a new
  // filter. The learned grip stays.
  void forget_slip() { slip_filter_.reset(); }
  // The need for the brakes, from now on (see GripEstimatorParams::urgent_headroom and regain_rate). An urgent need
  // counts at once, also for a vehicle that has no reading to update the estimate with.
  void set_braking_need(BrakingNeed need);
  void reset()
  {
    evidence_ = params_.nominal;
    caution_ = starting_caution();
    proven_ = 0.0;
    felt_ = 0.0;
    slid_ = false;
    rest_time_ = 0.0;
    braking_ = BrakingNeed::planned;
    limit_found_ = false;
    sliding_ = false;
    slip_measured_ = false;
    reading_.reset();
    slip_filter_.reset();
  }
  [[nodiscard]] auto estimate() const -> double { return std::min(evidence_, caution_); }
  // True when the last observation showed that the tires slide.
  [[nodiscard]] auto sliding() const -> bool { return sliding_; }
  // What the last observation measured of the grip: a slide or a slip reading on the bend of the tire curve gives the
  // grip (for a slide whose delivered acceleration the command limits, the middle of the range up to the IMU reading,
  // with the spread of a uniform range), and grip delivered without a slide gives a least grip. The caution and the recovery of the estimate with time
  // are not measurements, so they are never a reading. Empty when the last observation measured nothing.
  [[nodiscard]] auto reading() const -> const std::optional<GripReading>& { return reading_; }
  [[nodiscard]] auto params() const -> const GripEstimatorParams& { return params_; }

private:
  [[nodiscard]] auto read_grip(const GripObservation& observation, double delivered, bool sliding) const
    -> std::optional<GripReading>;
  [[nodiscard]] auto starting_caution() const -> double { return std::min(params_.initial, params_.nominal); }
  void prove(const GripObservation& observation, double delivered, bool sliding, double elapsed);
  void look_for_limit();
  // `value` after a rise with time at `rate`, within the headroom over the proven grip. It never lowers the value.
  [[nodiscard]] auto risen(double value, double rate, double elapsed) const -> double;
  // The slip after the filter, with the noise bound of the filtered ratio in its tolerance.
  [[nodiscard]] auto filtered(const TireSlip& slip, double elapsed) -> TireSlip;

  struct SlipFilter
  {
    double ratio{};
    double drive{};
    double variance{};// of the filtered ratio
  };

  GripEstimatorParams params_;
  double evidence_;// the grip that slides showed. It rises slowly to nominal.
  double caution_;// the ceiling for ground that the vehicle did not feel yet
  double proven_{};// [m/s²] see GripEstimatorParams::headroom
  double felt_{};// [m/s²] the delivered acceleration after a filter, so that one noisy reading proves nothing
  bool slid_{};// since the start
  double rest_time_{};// [s] since the vehicle came to rest
  BrakingNeed braking_{ BrakingNeed::planned };
  bool limit_found_{};// the tires slid in this urgent stop
  bool sliding_{};
  bool slip_measured_{};// true after the slip reads the grip. Then caution stops its rise with time.
  std::optional<GripReading> reading_;
  std::optional<SlipFilter> slip_filter_;
};

}// namespace control
