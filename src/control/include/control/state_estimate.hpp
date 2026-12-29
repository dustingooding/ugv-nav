#pragma once

#include <optional>

#include <Eigen/Dense>

#include "control/frame_transform.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// How well an estimator knows one quantity.
enum class EstimateStatus {
  initializing,// no usable value yet, for example the heading at rest before the first movement
  aligned,// the aiding sources keep the value within its covariance
  dead_reckoning,// no aiding source: the value comes from integration, and its covariance grows
  invalid,// the value must not be used
};

// Where the position comes from.
enum class PositionSource {
  none,
  code_only,// GNSS without corrections
  rtk_float,
  rtk_fixed,
  external_filter,// the solution of another navigation filter, for example the autopilot's
  ground_truth,// the simulation's truth, with the noise of the simulation when it adds noise
};

struct EstimateStatuses
{
  EstimateStatus position{ EstimateStatus::invalid };
  EstimateStatus heading{ EstimateStatus::invalid };
  EstimateStatus speed{ EstimateStatus::invalid };
};

// The slope of the ground under the vehicle, as the gradient of the height in the map frame: rise over run to the east
// and to the north.
struct GroundSlope
{
  double east{};
  double north{};
  Eigen::Matrix2d covariance{ Eigen::Matrix2d::Zero() };// of (east, north)

  // Rise over run along heading `yaw`, and to its left.
  [[nodiscard]] auto along(double yaw) const -> double;
  [[nodiscard]] auto across(double yaw) const -> double;

  // The standard deviations of the two.
  [[nodiscard]] auto deviation_along(double yaw) const -> double;
  [[nodiscard]] auto deviation_across(double yaw) const -> double;
};

// How the slope along the heading changes as the vehicle drives on.
struct SlopeTrend
{
  double change_per_meter{};// change of rise over run per meter along the heading
  double standard_deviation{};
};

// One reading of a sensor, with its standard deviation and the time at which the sensor read it.
struct Reading
{
  double value{};
  double standard_deviation{};// of the part that averages out over many readings
  double measured_at{};// [s]
  double scale_deviation{};// of the scale error, a fraction of the value that stays the same over many readings
};

// What the control side knows of the vehicle's state at one time, and how well it knows it. A navigation filter, an
// adapter for the solution of another filter, or the simulation's truth fills it. A producer gives each field that its
// source gives, and states the rest as missing: an empty optional, or the status invalid. A producer never states a
// smaller covariance than its source has.
// The scale error of the wheel speed: the wheels read `error` times the speed too much.
struct WheelScale
{
  double error{};
  double deviation{};
};

struct StateEstimate
{
  double valid_at{};// [s] the time that the estimate is for
  VehicleState state;// the best estimate of the pose and the speed
  Eigen::Matrix3d pose_covariance{ Eigen::Matrix3d::Zero() };// of (x, y, yaw)
  double speed_variance{};
  EstimateStatuses status{};
  PositionSource position_source{ PositionSource::none };
  // The vehicle's own filter failed, and the estimate comes from its backup (see EstimateSwitch).
  bool from_backup{ false };
  // Since the start of the estimator: the fixes whose position it did not use, and the times that it took another
  // position from fixes that agree with each other. At a reset, the position steps.
  int rejected_fixes{};
  int position_resets{};
  // Where the frame `odom` lies in `map`. The pose of the vehicle in `odom` never steps: a step of the pose in `map` is a
  // correction that is no movement of the vehicle, and it changes this transform.
  FrameTransform odom_to_map{};
  // The wheel speed corrects the speed, so the two do not show a small slip of the wheels.
  bool wheels_aid{ false };
  std::optional<WheelScale> wheel_scale{};// when the estimator learns it from the fixes
  std::optional<GroundSlope> slope{};
  std::optional<SlopeTrend> slope_trend{};

  // [m] The standard deviation of the position in its least certain direction.
  [[nodiscard]] auto position_standard_deviation() const -> double;
};

// The statuses of the estimate, where a quantity with a value that is not finite is invalid. Without a finite time, all of
// them are.
auto statuses_of_finite_values(const StateEstimate& estimate) -> EstimateStatuses;

// An estimate that states the state exactly: no covariance, every quantity aligned, from the ground truth. It has no
// slope.
auto exact_estimate(const VehicleState& state, double valid_at) -> StateEstimate;

// The slope of the ground under a body that lies in the ground plane, from the gravity terms of its inertial unit,
// at heading `yaw`. It has no covariance.
auto slope_from_gravity(const ImuReading& reading, double yaw) -> GroundSlope;

}// namespace control
