#pragma once

#include <cmath>
#include <optional>

#include <Eigen/Geometry>

#include "control/vehicle_state.hpp"
#include "sim/body_attitude.hpp"
#include "sim/surface_contact.hpp"

namespace sim {

// The true motion of the body at one time, in space. Every sensor on the body reads this one motion, so their readings
// agree with each other.
struct BodyMotion
{
  double time{};// [s]
  Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };// of base_link in the map frame (east, north, up)
  Eigen::Vector3d velocity{ Eigen::Vector3d::Zero() };// [m/s] of base_link in the map frame
  Eigen::Vector3d angular_rate{ Eigen::Vector3d::Zero() };// [rad/s] in the axes of base_link

  // [m/s] The velocity in the map frame of a point fixed on the body, `point` [m] in base_link.
  [[nodiscard]] auto velocity_of(const Eigen::Vector3d& point) const -> Eigen::Vector3d
  {
    return velocity + pose.linear() * angular_rate.cross(point);
  }

  // [rad] The heading that the nose of the body points to. On ground that slopes along and across, it is not the yaw of
  // the plant: the plant turns its yaw into the plane of the ground, and drives along the result.
  [[nodiscard]] auto heading() const -> double { return std::atan2(pose.linear()(1, 0), pose.linear()(0, 0)); }
};

// The turn from attitude `from` to attitude `to` as a rotation vector [rad], in the axes of the body.
[[nodiscard]] auto turn_between(const Eigen::Matrix3d& from, const Eigen::Matrix3d& to) -> Eigen::Vector3d;

// Gives the motion of a body that drives on the ground: base_link stays on the ground, and the body tilts about it on
// its suspension. The angular rate is the turn since the last call over the time.
class BodyMotionTracker
{
public:
  // `ground`: the ground frame under the vehicle, and `height` [m] of the ground there. `lateral_velocity` [m/s]:
  // positive to the left.
  auto update(const control::VehicleState& state,
    double lateral_velocity,
    const ContactFrame& ground,
    double height,
    const BodyTilt& tilt,
    double time) -> BodyMotion;

  void reset() { last_.reset(); }

private:
  std::optional<BodyMotion> last_;
};

}// namespace sim
