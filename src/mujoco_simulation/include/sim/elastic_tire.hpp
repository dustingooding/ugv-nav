#pragma once

#include <Eigen/Dense>

#include "sim/tire.hpp"

namespace sim {

struct ElasticTireParams
{
  TractionCurve traction{};
  // [m] The distance that the wheel rolls while the deflection builds up to 63% of its new value. It also gives the
  // stiffness at rest: the slope of the traction curve times the load over this length.
  double relaxation_length{ 0.1 };
  // [s] The damping of the deflection at rest, as the ratio of damping to stiffness.
  double damping_time{ 0.01 };
};

// The motion of the contact of a wheel over the ground [m/s].
struct ContactMotion
{
  double ground_speed{};// of the wheel center along the wheel heading
  double slip_speed{};// the speed of the tire surface less the ground speed, along the heading
  double lateral_speed{};// of the contact across the heading, positive left
};

// A tire that deflects before it slides, for a body whose contacts are not solved together with it.
// - In steady rolling, its force is that of the traction curve at the slip (see TractionCurve).
// - At rest there is no slip ratio. The deflection then holds the tire as a spring does, so a vehicle with locked
//   wheels stands still on a slope.
// - The deflection stops at the peak of the curve. More slip then slides the tire, and the force falls toward the
//   sliding grip.
class ElasticTire
{
public:
  explicit ElasticTire(const ElasticTireParams& params) : params_{ params } {}

  // Moves the tire by `dt` [s] and gives its force on the wheel, in the unit of `load`.
  auto update(const ContactMotion& motion, double load, double traction_coefficient, double dt) -> TireForce;
  void reset()
  {
    deflection_.setZero();
    slides_ = false;
  }

  // Whether the last force was that of a sliding tire.
  [[nodiscard]] auto slides() const -> bool { return slides_; }
  // [m] along the heading and across it.
  [[nodiscard]] auto deflection() const -> const Eigen::Vector2d& { return deflection_; }

private:
  ElasticTireParams params_;
  Eigen::Vector2d deflection_{ Eigen::Vector2d::Zero() };
  bool slides_{};
};

}// namespace sim
