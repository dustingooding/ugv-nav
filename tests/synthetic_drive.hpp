#pragma once

#include <cmath>
#include <functional>
#include <random>
#include <vector>

#include <Eigen/Geometry>

#include "control/gnss_reading.hpp"
#include "control/raw_imu.hpp"
#include "control/vehicle_state.hpp"
#include "estimation/navigation_filter.hpp"
#include "estimation/vehicle_readings.hpp"

// Drives given by formulas, with the exact readings of an IMU and a GNSS antenna on the vehicle.
namespace synthetic {

inline constexpr double imu_period{ 0.01 };
inline constexpr int readings_per_fix{ 10 };
inline constexpr double degree{ 0.017453292519943295 };

// The motion of base_link: the heading, the pitch (positive nose up) and the speed along the body at a time.
struct Drive
{
  std::function<double(double)> yaw;
  std::function<double(double)> pitch;
  std::function<double(double)> speed;

  [[nodiscard]] auto attitude(double time) const -> Eigen::Matrix3d
  {
    return (Eigen::AngleAxisd(yaw(time), Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(-pitch(time), Eigen::Vector3d::UnitY()))
      .toRotationMatrix();
  }
  [[nodiscard]] auto velocity(double time) const -> Eigen::Vector3d
  {
    return speed(time) * attitude(time).col(0);
  }
};

inline auto at_rest() -> Drive
{
  const auto zero = [](double) { return 0.0; };
  return { .yaw = zero, .pitch = zero, .speed = zero };
}

// A drive over hills, with bends to both sides and a changing speed.
inline auto winding() -> Drive
{
  return { .yaw = [](double t) { return 0.9 * std::sin(0.5 * t); },
    .pitch = [](double t) { return 0.06 * std::sin(0.3 * t); },
    .speed = [](double t) { return 4.0 + 1.5 * std::sin(0.4 * t); } };
}

// A straight at a constant speed.
inline auto cruising() -> Drive
{
  return { .yaw = [](double) { return 0.4; },
    .pitch = [](double) { return 0.0; },
    .speed = [](double) { return 4.0; } };
}

struct Moment
{
  double time{};
  Eigen::Vector3d position{ Eigen::Vector3d::Zero() };// of base_link
  Eigen::Vector3d velocity{ Eigen::Vector3d::Zero() };
  Eigen::Matrix3d attitude{ Eigen::Matrix3d::Identity() };
  Eigen::Vector3d angular_rate{ Eigen::Vector3d::Zero() };// in the axes of base_link
  Eigen::Vector3d angular_acceleration{ Eigen::Vector3d::Zero() };
  Eigen::Vector3d acceleration{ Eigen::Vector3d::Zero() };// in the map frame, of the interval before `time`
};

inline auto turn_between(const Eigen::Matrix3d& from, const Eigen::Matrix3d& to) -> Eigen::Vector3d
{
  const Eigen::AngleAxisd turn{ Eigen::Matrix3d{ from.transpose() * to } };
  return turn.angle() * turn.axis();
}

// The moments of a drive at each IMU reading. The rates are the averages over the interval before the reading.
inline auto moments_of(const Drive& drive, double duration) -> std::vector<Moment>
{
  constexpr double nudge{ 1e-3 };
  const auto rate_at = [&](double time) -> Eigen::Vector3d {
    return turn_between(drive.attitude(time - nudge), drive.attitude(time + nudge)) / (2.0 * nudge);
  };
  std::vector<Moment> moments{ { .velocity = drive.velocity(0.0), .attitude = drive.attitude(0.0), .angular_rate = rate_at(0.0) } };
  const int count = static_cast<int>(std::lround(duration / imu_period));
  for (int index = 1; index <= count; ++index) {
    const auto& last = moments.back();
    const double time = index * imu_period;
    const double middle = time - 0.5 * imu_period;
    Moment moment{ .time = time, .velocity = drive.velocity(time), .attitude = drive.attitude(time) };
    moment.position = last.position + imu_period / 6.0 * (last.velocity + 4.0 * drive.velocity(middle) + moment.velocity);
    moment.angular_rate = turn_between(last.attitude, moment.attitude) / imu_period;
    moment.angular_acceleration = (rate_at(middle + nudge) - rate_at(middle - nudge)) / (2.0 * nudge);
    moment.acceleration = (drive.velocity(middle + nudge) - drive.velocity(middle - nudge)) / (2.0 * nudge);
    moments.push_back(moment);
  }
  return moments;
}

struct Mounts
{
  Eigen::Isometry3d imu{ Eigen::Translation3d{ 0.3, -0.1, 0.4 } * Eigen::AngleAxisd{ 0.5, Eigen::Vector3d::UnitZ() } };
  Eigen::Vector3d antenna{ -0.2, 0.15, 1.0 };
};

inline auto imu_reading(const Drive& drive, const Moment& moment, const Mounts& mounts) -> control::RawImuReading
{
  const Eigen::Vector3d lever = mounts.imu.translation();
  const Eigen::Matrix3d attitude = drive.attitude(moment.time - 0.5 * imu_period);
  const Eigen::Vector3d gravity{ 0.0, 0.0, -control::standard_gravity };
  const Eigen::Vector3d force = attitude.transpose() * (moment.acceleration - gravity)
                                + moment.angular_acceleration.cross(lever)
                                + moment.angular_rate.cross(moment.angular_rate.cross(lever));
  return { .specific_force = mounts.imu.linear().transpose() * force,
    .angular_rate = mounts.imu.linear().transpose() * moment.angular_rate,
    .stamp = moment.time };
}

inline constexpr double position_noise{ 0.005 };
inline constexpr double velocity_noise{ 0.03 };

inline auto params(const Mounts& mounts = {}) -> estimation::NavigationFilterParams
{
  return { .imu_mount = mounts.imu,
    .antenna = mounts.antenna,
    .acceleration = { .white = 0.03, .bias = 0.05, .random_walk = 0.001 },
    .angular_rate = { .white = 0.002, .bias = 0.005, .random_walk = 0.0001 },
    .rtk_fixed = { .deviation = 0.01, .time = 60.0 },
    .rtk_float = { .deviation = 0.2, .time = 120.0 },
    .code_only = { .deviation = 0.7, .time = 300.0 },
    .compass = { .white = 0.005, .bias = 0.035, .random_walk = 0.0005 } };
}

inline auto fix_of(const Moment& moment, const Drive& drive, const Mounts& mounts) -> control::GnssReading
{
  constexpr double nudge{ 1e-3 };
  const Eigen::Vector3d rate =
    turn_between(drive.attitude(moment.time - nudge), drive.attitude(moment.time + nudge)) / (2.0 * nudge);
  const Eigen::Vector3d position = moment.position + moment.attitude * mounts.antenna;
  const Eigen::Vector3d velocity = moment.velocity + moment.attitude * rate.cross(mounts.antenna);
  const double deviation = std::hypot(position_noise, 0.01);
  return { .x = position.x(),
    .y = position.y(),
    .velocity_east = velocity.x(),
    .velocity_north = velocity.y(),
    .fix = control::GnssFix::rtk_fixed,
    .position_deviation = deviation,
    .velocity_deviation = velocity_noise,
    .stamp = moment.time,
    .vertical = control::GnssVertical{ .z = position.z(),
      .velocity_up = velocity.z(),
      .position_deviation = deviation,
      .velocity_deviation = velocity_noise } };
}

inline auto start_of(const Moment& moment) -> estimation::NavigationStart
{
  return { .time = moment.time,
    .position = moment.position,
    .velocity = moment.velocity,
    .attitude = moment.attitude,
    .angular_rate = moment.angular_rate,
    .position_deviation = 0.02,
    .velocity_deviation = 0.05,
    .tilt_deviation = 0.01,
    .yaw_deviation = 0.05 };
}

// The errors of one run, as `model` states them.
class RandomErrors
{
public:
  explicit RandomErrors(unsigned seed, const estimation::NavigationFilterParams& model = params())
    : random_{ seed }, model_{ model }
  {
    gyro_bias_ = model.angular_rate.bias * draw();
    accelerometer_bias_ = model.acceleration.bias * draw();
    offset_ = model.rtk_fixed.deviation * draw();
    compass_bias_ = model.compass.bias * draw().x();
    if (model.angular_rate.scale > 0.0) { gyro_scale_ += model.angular_rate.scale * draw(); }
    if (model.acceleration.scale > 0.0) { accelerometer_scale_ += model.acceleration.scale * draw(); }
  }

  auto draw() -> Eigen::Vector3d { return { normal_(random_), normal_(random_), normal_(random_) }; }

  void add_to(control::RawImuReading& reading)
  {
    const auto& model = model_;
    reading.angular_rate = reading.angular_rate.cwiseProduct(gyro_scale_).eval();
    reading.specific_force = reading.specific_force.cwiseProduct(accelerometer_scale_).eval();
    gyro_bias_ += model.angular_rate.random_walk * std::sqrt(imu_period) * draw();
    accelerometer_bias_ += model.acceleration.random_walk * std::sqrt(imu_period) * draw();
    reading.angular_rate += gyro_bias_ + model.angular_rate.white * draw();
    reading.specific_force += accelerometer_bias_ + model.acceleration.white * draw();
  }

  void add_to(control::GnssReading& fix)
  {
    const auto& model = model_.rtk_fixed;
    const double keep = std::exp(-imu_period * readings_per_fix / model.time);
    offset_ = keep * offset_ + model.deviation * std::sqrt(1.0 - keep * keep) * draw();
    const Eigen::Vector3d position = offset_ + position_noise * draw();
    const Eigen::Vector3d velocity = velocity_noise * draw();
    fix.x += position.x();
    fix.y += position.y();
    fix.vertical->z += position.z();
    fix.velocity_east += velocity.x();
    fix.velocity_north += velocity.y();
    fix.vertical->velocity_up += velocity.z();
  }

  void add_to(estimation::CompassReading& compass)
  {
    const auto& model = model_.compass;
    compass_bias_ += model.random_walk * std::sqrt(imu_period) * draw().x();
    compass.yaw += compass_bias_ + model.white * draw().x();
  }

private:
  std::mt19937 random_;
  estimation::NavigationFilterParams model_;
  std::normal_distribution<double> normal_{ 0.0, 1.0 };
  Eigen::Vector3d gyro_bias_;
  Eigen::Vector3d accelerometer_bias_;
  Eigen::Vector3d offset_;
  double compass_bias_{};
  Eigen::Vector3d gyro_scale_{ Eigen::Vector3d::Ones() };
  Eigen::Vector3d accelerometer_scale_{ Eigen::Vector3d::Ones() };
};

// The mean of `runs` chi-squared values with `freedom` degrees of freedom stays within this of `freedom`: three
// standard deviations.
inline auto chi_squared_band(int freedom, int runs) -> double { return 3.0 * std::sqrt(2.0 * freedom / runs); }

}// namespace synthetic
