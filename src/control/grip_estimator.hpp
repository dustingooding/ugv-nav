#pragma once

#include <limits>

namespace control {

// Acceleration in the vehicle's frame of travel [m/s²].
struct PlanarAcceleration
{
  double longitudinal{};
  double lateral{};
};

// What the controller asked of the ground over one control interval, and what it measurably got.
struct GripObservation
{
  PlanarAcceleration demanded;
  PlanarAcceleration delivered;
};

struct GripEstimatorParams
{
  double nominal{ std::numeric_limits<double>::infinity() };// the vehicle's own grip on good ground, μ·g [m/s²]
  double drop_time_constant{ 0.2 };// how fast a slide lowers the estimate [s]
  double recovery_rate{ 0.05 };// how fast the estimate drifts back up to nominal without a slide [m/s² per s]
  double shortfall_threshold{ 0.15 };// demanded minus delivered [m/s²] below which a shortfall is noise

  auto operator==(const GripEstimatorParams&) const -> bool = default;
};

// Estimate of the grip available: the radius of the friction circle the ground currently offers. Local
// measurements only: it learns the grip when the vehicle gets measurably less acceleration than it asked for (a
// slide), rises at once to any grip it sees the ground deliver, and otherwise drifts slowly back toward nominal.
class GripEstimator
{
public:
  explicit GripEstimator(GripEstimatorParams params) : params_{ params }, estimate_{ params.nominal } {}

  void update(const GripObservation& observation, double elapsed);
  void reset() { estimate_ = params_.nominal; }
  [[nodiscard]] auto estimate() const -> double { return estimate_; }
  [[nodiscard]] auto params() const -> const GripEstimatorParams& { return params_; }

private:
  GripEstimatorParams params_;
  double estimate_;
};

}// namespace control
