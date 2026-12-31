#include "sim/elastic_tire.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

namespace {
  // The slope of the brush curve 1 − (1 − s)³ at no slip, in grips per peak slip.
  constexpr double brush_slope = 3.0;

  // [rad] A peak slip angle near a quarter turn has no tangent. Only friction far above that of real ground gives one.
  constexpr double most_peak_angle = 1.2;

  auto brush(double slip) -> double { return 1.0 - std::pow(1.0 - slip, 3); }

  auto limited(const Eigen::Vector2d& value, double most) -> Eigen::Vector2d
  {
    const double size = value.norm();
    return size > most ? Eigen::Vector2d{ value * (most / size) } : value;
  }
}// namespace

auto ElasticTire::update(const ContactMotion& motion, double load, double traction_coefficient, double dt) -> TireForce
{
  const double grip = traction_coefficient * load;
  if (grip <= 0.0) {
    reset();
    return {};
  }
  const auto peak = peak_slip(params_.traction, traction_coefficient);
  // [m] The deflection at the peak of the curve, along the heading and across it.
  const Eigen::Array2d peak_deflection =
    params_.relaxation_length * Eigen::Array2d{ peak.ratio, std::tan(std::min(peak.angle, most_peak_angle)) };
  const double wheel_speed = motion.ground_speed + motion.slip_speed;
  const double reference = std::max(std::abs(motion.ground_speed), std::abs(wheel_speed));
  const Eigen::Vector2d slip_velocity{ motion.slip_speed, -motion.lateral_speed };

  // Slip deflects the tire. Rolling takes the deflected tread out of the contact, over the relaxation length. The
  // implicit step is stable at each speed.
  const Eigen::Vector2d before = deflection_;
  const Eigen::Vector2d free = (before + slip_velocity * dt) / (1.0 + reference * dt / params_.relaxation_length);
  const Eigen::Vector2d free_fraction = free.array() / peak_deflection;
  const Eigen::Vector2d fraction = limited(free_fraction, 1.0);
  deflection_ = fraction.array() * peak_deflection;

  // A tire at rest that slides only across has no speed to measure its slip against: it slides fully.
  slides_ = free_fraction.norm() >= 1.0;
  const Eigen::Vector2d slip_deflection = slip_velocity.array() * params_.relaxation_length / peak_deflection;
  const double sliding_strength =
    reference > 0.0 ? sliding_fraction_at(slip_deflection.norm() / reference, params_.traction) : params_.traction.sliding_fraction;
  const double strength = slides_ ? sliding_strength : 1.0;

  const double size = fraction.norm();
  const Eigen::Vector2d elastic =
    size > 0.0 ? Eigen::Vector2d{ fraction * (strength * brush(size) / size) } : Eigen::Vector2d::Zero();
  const Eigen::Vector2d damping =
    ((deflection_ - before).array() / peak_deflection * (brush_slope * params_.damping_time / dt)).matrix();
  const Eigen::Vector2d force = grip * limited(elastic + damping, strength);
  return { .drive = force.x(), .lateral = force.y() };
}

}// namespace sim
