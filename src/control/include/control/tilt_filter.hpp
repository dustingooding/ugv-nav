#pragma once

#include <optional>

#include <Eigen/Core>

namespace control {

// [m/s²] The acceleration of base_link along and across the body, from a source other than the IMU.
struct PlanarMotion
{
  double longitudinal_acceleration{};
  double lateral_acceleration{};
};

// Gravity in the axes of base_link, from the gyro and the accelerometer. The gyro turns gravity each sample. With an
// acceleration from another source, gravity moves toward the gravity that the accelerometer shows (that acceleration
// minus the specific force) with `time_constant`. Without it, the gyro alone carries gravity.
class TiltFilter
{
public:
  explicit TiltFilter(double time_constant) : time_constant_{ time_constant } {}

  // `specific_force` [m/s²] and `angular_rate` [rad/s] of base_link, in its axes; `dt` [s] since the last sample. The
  // first sample gives gravity as the specific force of a unit at rest, less `motion` when given.
  void update(const Eigen::Vector3d& specific_force,
    const Eigen::Vector3d& angular_rate,
    const std::optional<PlanarMotion>& motion,
    double dt);

  // [m/s²] Gravity in the axes of base_link. Empty before the first sample.
  [[nodiscard]] auto gravity() const -> std::optional<Eigen::Vector3d> { return gravity_; }

  void reset() { gravity_.reset(); }

private:
  double time_constant_{};
  std::optional<Eigen::Vector3d> gravity_;
};

}// namespace control
