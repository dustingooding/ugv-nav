#pragma once

#include <optional>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "control/gnss_reading.hpp"
#include "control/raw_imu.hpp"
#include "control/sensor_spec.hpp"
#include "control/state_estimate.hpp"
#include "estimation/slope_estimator.hpp"
#include "estimation/vehicle_readings.hpp"

namespace estimation {

// The part of a GNSS position error that stays from one fix to the next: a first-order Gauss-Markov error.
struct CorrelatedError
{
  double deviation{};// [m] at its steady state
  double time{ 60.0 };// [s] its correlation time
};

// Which positions of the fixes the filter uses. A position too far from the estimate, for the covariance of the two, is
// an outlier (multipath, a wrong fix), or the estimate is wrong. The fixes that follow tell the two apart: when they
// agree with each other for the settle time, the estimate is wrong.
struct PositionGateParams
{
  double most_deviations{ 5.0 };// a position this many standard deviations away, or more, is too far
  double settle_time{ 3.0 };// [s]
  // [s] After a time with no fix, or when the fix is of a better kind than the last one used, the estimate is the less
  // certain of the two.
  double short_settle_time{ 0.3 };

  auto operator==(const PositionGateParams&) const -> bool = default;
};

// Which readings the filter trusts, and how much. The sensors do not state these values.
struct NavigationFilterTuning
{
  PositionGateParams position_gate{};
  // A wheel speed more than this many standard deviations from the estimate shows wheels that spin or lock.
  double wheel_gate_deviations{ 3.0 };
  // The least noise of each fix, as a fraction of the deviation that it states. The rest is the correlated error.
  double least_noise_fraction{ 0.1 };
  // [s] The error of a scale factor of the IMU keeps its sign for about this time: one maneuver.
  double maneuver_time{ 2.0 };

  auto operator==(const NavigationFilterTuning&) const -> bool = default;
};

// How a vehicle can move while the IMU is silent. One reading does not show what happened in a gap, so the filter adds
// this movement to its covariance.
struct ImuGapParams
{
  double longest{ 0.1 };// [s] between two readings, or it is a gap
  double acceleration{ 3.0 };// [m/s²]
  double tilt_rate{ 0.05 };// [rad/s]
  double yaw_rate{ 0.5 };// [rad/s]
  double most_yaw{ 1.0 };// [rad]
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
  double wheel_scale_deviation{ 0.02 };// of the wheel speed, a fraction of the speed, at the start
  double wheel_scale_walk{ 0.0005 };// [1/√s] of the wheel scale, for example as the tires grow with the speed
  // Tires that grip still slip by a fraction of the speed that follows the drive and the slope: a first-order
  // Gauss-Markov error. As noise of each reading, it would make the speed look more certain than it is.
  double wheel_slip_deviation{ 0.015 };
  double wheel_slip_time{ 5.0 };// [s] its correlation time
  double wheel_aid_after{ 1.0 };// [s] without a fix, the wheel speed corrects the motion too
  NavigationFilterTuning tuning{};
  ImuGapParams imu_gap{};
  double least_position_step{ 0.1 };// [m] a fix that moves the position at least this far makes it step
  double aligned_yaw_deviation{ 0.1 };// [rad] with a larger deviation, the heading is not aligned yet
  // With a larger deviation, the estimate states the heading or the speed as invalid.
  double most_yaw_deviation{ 0.5 };// [rad]
  double most_speed_deviation{ 1.0 };// [m/s]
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
  double gyro_scale{};// the gyro reads this fraction of the turn rate about the vertical axis of base_link too much
  double wheel_scale{};// the wheels read this fraction of the speed too much, at all times
  double wheel_slip{};// and this fraction for a time, as the tires slip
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
// three each and in this order, and then the bias of the compass, the scale of the wheel speed, the slip of the wheels
// and the scale of the gyro in a turn.
//
// The GNSS offset is a state because the slow error of the fixes looks like a movement of the vehicle. No reading here
// shows it, so the position is never more certain than that error, however many fixes come.
//
// GNSS shows the heading only while the vehicle speeds up, slows down or turns. At a constant speed on a straight the
// covariance of the heading is true only with `RollingStraight` readings, and at rest only with `Standstill` readings.
// With GNSS alone it is too small: after 60 s with a gyro bias of 0.005 rad/s it states 0.08 rad for an error of
// 0.37 rad.
//
// While fixes come, a wheel speed corrects only its scale and its slip, so that a slip of the wheels stays the
// difference between the wheel speed and the estimate. Without fixes it corrects the motion too, and the estimate says
// that the wheels aid it. A wheel speed that is too far from the estimate shows wheels that spin or lock, and changes
// nothing.
//
// A fix whose position is too far from the estimate corrects only the velocity (see PositionGateParams). When such
// fixes agree with each other for the settle time, the position starts again at the fix, in one step. The heading and
// the velocity stay as they are.
class NavigationFilter
{
public:
  static constexpr int error_size = 22;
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
  void correct(const WheelSpeed& wheels);

  [[nodiscard]] auto state() const -> const NavigationState& { return state_; }
  [[nodiscard]] auto covariance() const -> const Covariance& { return covariance_; }

  // The pose and the speed of base_link. The speed is along the vehicle, so on a slope along the
  // slope, as the wheels read it.
  [[nodiscard]] auto estimate() const -> control::StateEstimate;

  [[nodiscard]] auto base_link() const -> BaseLinkState;

private:
  // What a reading can correct. At standstill, only a reading that shows the heading corrects the heading.
  enum class Corrects { motion, heading_too, only_wheels };

  template<int Size>
  void apply(const Eigen::Vector<double, Size>& innovation,
    const Eigen::Matrix<double, Size, error_size>& jacobian,
    const Eigen::Vector<double, Size>& variance,
    Corrects corrects = Corrects::motion);
  [[nodiscard]] auto stands_still() const -> bool;
  void expect_fix(control::GnssFix fix);
  [[nodiscard]] auto uses_position(const control::GnssReading& fix) -> bool;
  [[nodiscard]] auto settle_time_of(control::GnssFix fix) const -> double;
  void restart_position(double deviation);
  void widen_for_gap(double duration);
  [[nodiscard]] auto correlated_error(control::GnssFix fix) const -> const CorrelatedError&;

  NavigationFilterParams params_;
  NavigationState state_;
  Covariance covariance_{ Covariance::Zero() };
  Eigen::Vector3d angular_rate_{ Eigen::Vector3d::Zero() };// [rad/s] of the last reading, with no bias
  std::optional<control::GnssFix> fix_;// the kind of the last fix
  std::optional<double> last_standstill_;// [s]
  std::optional<double> last_fix_;// [s]
  std::optional<double> last_position_;// [s] of the last fix whose position corrected the state
  std::optional<control::GnssFix> last_position_fix_;// its kind
  // Fixes, one after the other, that are too far from the estimate and agree with each other.
  struct OtherPosition
  {
    Eigen::Vector2d offset;// [m] of the last of them from the estimate
    double since{};// [s] the time of the first
    double settle_time{};// [s]
  };
  std::optional<OtherPosition> other_position_;
  int rejected_fixes_{};
  int position_resets_{};
  Eigen::Vector2d position_steps_{ Eigen::Vector2d::Zero() };// [m]
  std::optional<double> last_wheel_aid_;// [s]
};

}// namespace estimation
