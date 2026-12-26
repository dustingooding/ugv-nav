#pragma once

#include <optional>

#include <Eigen/Geometry>

#include "control/chassis.hpp"
#include "control/gnss_reading.hpp"
#include "control/imu_mount.hpp"
#include "control/raw_imu.hpp"
#include "control/sensor_spec.hpp"
#include "control/state_estimate.hpp"
#include "estimation/clock_mapping.hpp"
#include "estimation/replaying_filter.hpp"
#include "estimation/ring_buffer.hpp"
#include "estimation/slope_estimator.hpp"
#include "estimation/start_at_rest.hpp"

namespace estimation {

// When the vehicle stands still: its command holds it, and over `window` the IMU readings vary by no more than their
// noise, the wheels do not turn, and the fixes show no speed: neither the last one nor the mean of those within
// `fix_window`. At a constant 0.2 m/s the IMU reads as at rest, the speed is within the noise of one fix, and a motor
// controller cannot read it. The mean shows it, for example when the brakes just carry a slope. The sensors do not show
// a slower crawl.
//
// After the start of the filter, all this must be true for `settle_time`: steady braking reads as at rest too, but it ends
// in that time from a speed that the wheels do not show. Without fixes, the estimate must show no speed.
struct StandstillParams
{
  double window{ 0.5 };// [s]
  double noise_ratio{ 2.0 };// the most that the IMU readings vary, over their white noise
  double fix_window{ 1.0 };// [s]
  double fix_deviations{ 4.0 };// the most speed of a fix or of the estimate, in standard deviations
  // [m/s] Without fixes, a larger estimated speed than this and fix_deviations shows that the vehicle moves.
  double most_estimated_speed{ 0.5 };
  double settle_time{ 1.0 };// [s]
  double wheel_deviation{};// [m/s] of the wheel speed
  double velocity_deviation{ 0.01 };// [m/s] that a standstill reading states
  double turn_rate_deviation{ 0.0005 };// [rad/s] that a standstill reading states
  double period{ 0.05 };// [s] between the standstill readings
};

// How much the wheels slip sideways: hypot(least_deviation, slip_per_force · the side force per unit mass). The IMU
// reads that force, from a bend and from a side slope.
struct RollingParams
{
  double least_deviation{ 0.03 };// [m/s]
  double slip_per_force{ 0.1 };// [m/s per m/s²]
  double period{ 0.2 };// [s] between the readings, because the slip in a bend is not independent noise
};

struct WheelSpeedParams
{
  double noise{};// [m/s]
  double period{ 0.1 };// [s] between the readings that the filter uses
  // [s] After a slide, the filter gets no wheel speed for this time. On slippery ground the tires slip much between
  // two slides too.
  double wait_after_slide{ 3.0 };
};

struct CompassParams
{
  double white{};// [rad]
  double drive_coupling{};// [rad] the heading error from the motor current at full drive
  double period{ 0.5 };// [s] between the readings that the filter uses, because the error of the current stays
};

struct StateEstimatorParams
{
  NavigationFilterParams filter;
  ReplayParams replay;
  ClockMappingParams imu_clock;
  ClockMappingParams gnss_clock;
  StandstillParams standstill;
  RollingParams rolling;
  CompassParams compass;
  WheelSpeedParams wheels;
  SlopeParams slope;
  double start_rest{ 1.0 };// [s] of standstill before the start
  double turn_time_constant{ 0.03 };// [s] of the angular acceleration (see control::LeverArmFilter)
};

// The parameters for the sensors of a vehicle with these mounts in base_link, this suspension and this slip of its tires
// (see control::Chassis).
auto state_estimator_params(const control::SensorSet& sensors,
  const Eigen::Isometry3d& imu_mount,
  const Eigen::Isometry3d& antenna,
  const control::SuspensionResponse& suspension,
  const control::GrippingSlip& slip) -> StateEstimatorParams;

// The producer of the state estimate from the readings of the sensors as they arrive. It gives each reading its time on
// the local clock, starts the filter while the vehicle stands still, and tells the filter when the vehicle stands still
// and when its wheels roll with no side slip.
//
// Date each reading when it comes in. A program that looks for readings every 10 ms and dates them then puts its
// estimate up to 10 ms late, which is 4 cm at 4 m/s.
//
// Give it the readings in the order of their arrival [s] on the local clock.
class StateEstimator
{
public:
  explicit StateEstimator(const StateEstimatorParams& params);

  void receive(const control::RawImuReading& reading, double arrival);
  void receive(const control::GnssReading& fix, double arrival);

  // The heading of the compass, dated on the local clock. `drive_fraction`: the drive over the full drive.
  void receive_compass(const control::Reading& heading, double drive_fraction);

  // The speed of the driven wheels. Empty: the wheel speed sensor cannot read so low a speed, or there is none.
  // It carries the speed of the estimate while no fix comes (see NavigationFilter).
  void receive_wheel_speed(const std::optional<control::Reading>& speed);

  // Whether the command holds the vehicle: the drive does not push it, or its sides have to stand still.
  void set_held(bool held) { held_ = held; }

  // In a slide the wheels slip: the filter then gets no rolling reading and no wheel speed.
  void set_sliding(bool sliding);

  // The estimate for the time of the newest IMU reading, with the slope of the ground. Empty before the start.
  [[nodiscard]] auto estimate() const -> std::optional<control::StateEstimate>;

  // The motion of base_link from the newest IMU reading, less the biases, and gravity from the attitude of the filter.
  // Empty before the start.
  [[nodiscard]] auto imu() const -> const std::optional<control::ImuReading>& { return imu_; }

  [[nodiscard]] auto stands_still() const -> bool { return stands_still_; }
  // The filter. Empty before the start.
  [[nodiscard]] auto filter() const -> const std::optional<ReplayingFilter>& { return filter_; }

  // Starts again, as at construction.
  void reset();

private:
  [[nodiscard]] auto shows_standstill() const -> bool;
  void remember(const control::GnssReading& fix);
  [[nodiscard]] auto shows_speed() const -> bool;
  [[nodiscard]] auto mean_fix_shows_speed() const -> bool;
  [[nodiscard]] auto fix_is_old() const -> bool;
  // Whether the command, the wheels and the speed all allow a standstill.
  [[nodiscard]] auto may_stand_still() const -> bool;
  void try_start();
  void tell_motion();
  [[nodiscard]] auto motion_of_base_link(const control::RawImuReading& reading, double dt) -> control::ImuReading;

  StateEstimatorParams params_;
  ClockMapping imu_clock_;
  ClockMapping gnss_clock_;
  RingBuffer<control::RawImuReading> recent_;// the IMU readings of the standstill window
  std::optional<control::GnssReading> fix_;// the newest
  RingBuffer<control::GnssReading> recent_fixes_;// within fix_window, in the order of their stamps
  std::optional<CompassReading> compass_;// the newest
  std::optional<control::Reading> wheel_speed_;
  std::optional<ReplayingFilter> filter_;
  control::LeverArmFilter lever_arm_;
  SlopeEstimator slope_;
  std::optional<control::ImuReading> imu_;
  Eigen::Vector3d rest_force_sum_{ Eigen::Vector3d::Zero() };
  int rest_readings_{};
  std::optional<double> rest_since_;
  std::optional<double> last_motion_reading_;
  std::optional<double> last_compass_used_;
  std::optional<double> last_wheel_speed_used_;
  bool stands_still_{ false };
  std::optional<double> still_since_;// [s] since when the vehicle may stand still
  bool held_{ true };
  bool sliding_{ false };
  std::optional<double> last_slide_;// [s]
};

}// namespace estimation
