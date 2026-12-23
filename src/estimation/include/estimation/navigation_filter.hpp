#pragma once

#include <optional>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "control/gnss_reading.hpp"
#include "control/raw_imu.hpp"
#include "control/sensor_spec.hpp"
#include "control/state_estimate.hpp"
#include "estimation/vehicle_readings.hpp"

namespace estimation {

// The part of a GNSS position error that stays from one fix to the next: a first-order Gauss-Markov error.
struct CorrelatedError
{
  double deviation{};// [m] at its steady state
  double time{ 60.0 };// [s] its correlation time
};

struct NavigationFilterParams
{
  Eigen::Isometry3d imu_mount{ Eigen::Isometry3d::Identity() };// the pose of the IMU in base_link
  Eigen::Vector3d antenna{ Eigen::Vector3d::Zero() };// [m] the GNSS antenna in base_link
  control::ErrorModel acceleration;// [m/s²] of each axis of the IMU
  control::ErrorModel angular_rate;// [rad/s] of each axis of the IMU
  CorrelatedError rtk_fixed;
  CorrelatedError rtk_float;
  CorrelatedError code_only;
  control::ErrorModel compass;// [rad] of the heading
  double aligned_yaw_deviation{ 0.1 };// [rad] with a larger deviation, the heading is not aligned yet
};

// Where the vehicle is and how it moves at one time. The map frame is east, north, up.
struct NavigationState
{
  double time{};// [s]
  Eigen::Vector3d position{ Eigen::Vector3d::Zero() };// [m] of the IMU in the map frame
  Eigen::Vector3d velocity{ Eigen::Vector3d::Zero() };// [m/s] of the IMU in the map frame
  Eigen::Matrix3d attitude{ Eigen::Matrix3d::Identity() };// turns the axes of base_link into the map frame
  Eigen::Vector3d gyro_bias{ Eigen::Vector3d::Zero() };// [rad/s] in the axes of base_link
  Eigen::Vector3d accelerometer_bias{ Eigen::Vector3d::Zero() };// [m/s²] in the axes of base_link
  Eigen::Vector3d gnss_offset{ Eigen::Vector3d::Zero() };// [m] the correlated error of the GNSS position
  double compass_bias{};// [rad]
};

// The start of the filter: base_link and its standard deviations.
struct NavigationStart
{
  double time{};
  Eigen::Vector3d position{ Eigen::Vector3d::Zero() };// [m] of base_link
  Eigen::Vector3d velocity{ Eigen::Vector3d::Zero() };// [m/s] of base_link
  Eigen::Matrix3d attitude{ Eigen::Matrix3d::Identity() };
  Eigen::Vector3d angular_rate{ Eigen::Vector3d::Zero() };// [rad/s] in the axes of base_link
  double position_deviation{};// [m] of each axis
  double velocity_deviation{};// [m/s] of each axis
  double tilt_deviation{};// [rad] of the roll and of the pitch
  double yaw_deviation{};// [rad]
};

// An error-state Kalman filter for the motion of the vehicle. The IMU predicts the state. The GNSS position and
// velocity of the antenna, the compass and what the vehicle is known to do correct it. The covariance is that of the
// error: the position, the velocity, the turn of the attitude in the map frame, the two biases and the GNSS offset,
// three each and in this order, and then the bias of the compass.
//
// The GNSS offset is a state because the slow error of the fixes looks like a movement of the vehicle. No reading here
// shows it, so the position is never more certain than that error, however many fixes come.
//
// GNSS shows the heading only while the vehicle speeds up, slows down or turns. At a constant speed on a straight the
// covariance of the heading is true only with `RollingStraight` readings, and at rest only with `Standstill` readings.
// With GNSS alone it is too small: after 60 s with a gyro bias of 0.005 rad/s it states 0.08 rad for an error of
// 0.37 rad.
class NavigationFilter
{
public:
  static constexpr int error_size = 19;
  static constexpr int gyro_bias_index = 9;// of its first part in the covariance
  static constexpr int accelerometer_bias_index = 12;
  using Covariance = Eigen::Matrix<double, error_size, error_size>;

  NavigationFilter(const NavigationFilterParams& params, const NavigationStart& start);

  // Moves the state to the time of `reading` (its stamp, on the local clock). A reading that is not newer than the
  // state changes nothing.
  void predict(const control::RawImuReading& reading);

  // Corrects the state with a fix for the time of the state.
  void correct(const control::GnssReading& fix);

  // Corrects the state with what the vehicle is known to do, or with the compass, for the time of the state.
  void correct(const Standstill& standstill);
  void correct(const RollingStraight& rolling);
  void correct(const CompassReading& compass);

  [[nodiscard]] auto state() const -> const NavigationState& { return state_; }
  [[nodiscard]] auto covariance() const -> const Covariance& { return covariance_; }

  // The pose and the speed of base_link. The speed is along the vehicle, so on a slope along the
  // slope, as the wheels read it.
  [[nodiscard]] auto estimate() const -> control::StateEstimate;

private:
  template<int Size>
  void apply(const Eigen::Vector<double, Size>& innovation,
    const Eigen::Matrix<double, Size, error_size>& jacobian,
    const Eigen::Vector<double, Size>& variance,
    bool shows_heading = false);
  [[nodiscard]] auto stands_still() const -> bool;
  void expect_fix(control::GnssFix fix);
  [[nodiscard]] auto correlated_error(control::GnssFix fix) const -> const CorrelatedError&;

  NavigationFilterParams params_;
  NavigationState state_;
  Covariance covariance_{ Covariance::Zero() };
  Eigen::Vector3d angular_rate_{ Eigen::Vector3d::Zero() };// [rad/s] of the last reading, with no bias
  std::optional<control::GnssFix> fix_;// the kind of the last fix
  std::optional<double> last_standstill_;// [s]
};

}// namespace estimation
