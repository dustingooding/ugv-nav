#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include "control/imu_mount.hpp"
#include "control/raw_imu.hpp"
#include "control/sensor_spec.hpp"
#include "sim/body_attitude.hpp"
#include "sim/sensor_errors.hpp"

namespace sim {

// An inertial unit at a mount of the vehicle. Each reading is the true specific force and angular rate of the unit, in
// its axes, with the tilt of the body on its suspension and the errors of each axis, stamped on the unit's clock. It
// arrives through the timing of the unit.
class ImuUnit
{
public:
  ImuUnit(const control::ImuSpec& spec, const Eigen::Isometry3d& mount, std::uint32_t seed);

  // `truth`: what the plant's IMU reads at true time `time` (the acceleration of the mount point with gravity removed,
  // in the axes of the unit, the yaw rate, and the gravity terms in the plane of the ground); `tilt`: the body against
  // the ground; `ground`: the orientation of the ground frame under the vehicle in the world (columns forward, left,
  // normal), when the terrain gives it. Its change between calls gives the roll and pitch rate of the ground frame, as
  // the vehicle drives over a crest or into a dip.
  void update(const control::MountedImuReading& truth,
    const BodyTilt& tilt,
    double time,
    const std::optional<Eigen::Matrix3d>& ground = std::nullopt);

  // The readings that arrived by `time`, in the order of their arrival.
  [[nodiscard]] auto arrived(double time) -> std::vector<control::RawImuReading>;

  // Starts the errors, the clock and the stream again, as at construction.
  void reset();

private:
  void start();

  control::ImuSpec spec_;
  Eigen::Matrix3d to_base_;
  std::uint32_t seed_;
  SourceClock clock_;
  std::optional<SampleStream<control::RawImuReading>> stream_;
  std::vector<ErrorProcess> acceleration_errors_;
  std::vector<ErrorProcess> angular_rate_errors_;
  std::optional<double> last_sample_time_;
  std::optional<Eigen::Matrix3d> last_ground_;
  double last_update_time_{};
  Eigen::Vector2d ground_rate_{ Eigen::Vector2d::Zero() };// [rad/s] roll and pitch rate of the ground frame
};

}// namespace sim
