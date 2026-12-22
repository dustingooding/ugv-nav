#include "control/tilt_filter.hpp"

#include <algorithm>

#include "control/vehicle_state.hpp"

namespace control {

namespace {
  // The gravity that the accelerometer shows: the acceleration of base_link minus the specific force.
  auto shown_gravity(const Eigen::Vector3d& specific_force, const std::optional<PlanarMotion>& motion) -> Eigen::Vector3d
  {
    const PlanarMotion acceleration = motion.value_or(PlanarMotion{});
    return Eigen::Vector3d{ acceleration.longitudinal_acceleration, acceleration.lateral_acceleration, 0.0 }
           - specific_force;
  }

  auto with_standard_size(const Eigen::Vector3d& gravity) -> Eigen::Vector3d
  {
    const double size = gravity.norm();
    if (size <= 0.0) { return { 0.0, 0.0, -standard_gravity }; }
    return gravity * (standard_gravity / size);
  }
}// namespace

void TiltFilter::update(const Eigen::Vector3d& specific_force,
  const Eigen::Vector3d& angular_rate,
  const std::optional<PlanarMotion>& motion,
  double dt)
{
  if (not gravity_) {
    gravity_ = with_standard_size(shown_gravity(specific_force, motion));
    return;
  }
  // Gravity stays fixed in the world while the body turns under it: in the body, it turns the other way.
  Eigen::Vector3d gravity = *gravity_ - angular_rate.cross(*gravity_) * dt;
  if (motion and time_constant_ > 0.0) {
    const double gain = std::min(1.0, dt / time_constant_);
    gravity += gain * (shown_gravity(specific_force, motion) - gravity);
  }
  gravity_ = with_standard_size(gravity);
}

}// namespace control
