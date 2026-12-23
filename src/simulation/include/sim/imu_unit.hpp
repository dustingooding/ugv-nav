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
#include "sim/body_motion.hpp"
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

  // The true motion of the body, each physics step. As a unit that integrates between its samples, each reading is the
  // average over the time since the last sample, so the first call gives no reading.
  void update(const BodyMotion& motion);

  // The readings that arrived by `time`, in the order of their arrival.
  [[nodiscard]] auto arrived(double time) -> std::vector<control::RawImuReading>;
  // The same, each with the time of its arrival: an interface that dates each reading when it comes in.
  [[nodiscard]] auto arrivals(double time) -> std::vector<StreamSample<control::RawImuReading>>;

  // Starts the errors, the clock and the stream again, as at construction.
  void reset();

private:
  void start();
  // Sends the true specific force and angular rate of the unit, in its axes, with its errors.
  void sample(const Eigen::Vector3d& force, const Eigen::Vector3d& rate, double time);

  control::ImuSpec spec_;
  Eigen::Isometry3d mount_;
  Eigen::Matrix3d to_base_;
  std::uint32_t seed_;
  SourceClock clock_;
  std::optional<SampleStream<control::RawImuReading>> stream_;
  std::vector<ErrorProcess> acceleration_errors_;
  std::vector<ErrorProcess> angular_rate_errors_;
  std::optional<double> last_sample_time_;
  std::optional<BodyMotion> last_motion_;// at the last sample
  std::optional<Eigen::Matrix3d> last_ground_;
  double last_update_time_{};
  Eigen::Vector2d ground_rate_{ Eigen::Vector2d::Zero() };// [rad/s] roll and pitch rate of the ground frame
};

}// namespace sim
