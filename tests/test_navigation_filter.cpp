#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <functional>
#include <random>
#include <vector>

#include "control/angles.hpp"
#include "control/vehicle_state.hpp"
#include "estimation/navigation_filter.hpp"

using Catch::Approx;

namespace {

constexpr double imu_period{ 0.01 };
constexpr int readings_per_fix{ 10 };
constexpr double degree{ 0.017453292519943295 };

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

auto at_rest() -> Drive
{
  const auto zero = [](double) { return 0.0; };
  return { .yaw = zero, .pitch = zero, .speed = zero };
}

// A drive over hills, with bends to both sides and a changing speed.
auto winding() -> Drive
{
  return { .yaw = [](double t) { return 0.9 * std::sin(0.5 * t); },
    .pitch = [](double t) { return 0.06 * std::sin(0.3 * t); },
    .speed = [](double t) { return 4.0 + 1.5 * std::sin(0.4 * t); } };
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

auto turn_between(const Eigen::Matrix3d& from, const Eigen::Matrix3d& to) -> Eigen::Vector3d
{
  const Eigen::AngleAxisd turn{ Eigen::Matrix3d{ from.transpose() * to } };
  return turn.angle() * turn.axis();
}

// The moments of a drive at each IMU reading. The rates are the averages over the interval before the reading.
auto moments_of(const Drive& drive, double duration) -> std::vector<Moment>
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

auto imu_reading(const Drive& drive, const Moment& moment, const Mounts& mounts) -> control::RawImuReading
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

constexpr double position_noise{ 0.005 };
constexpr double velocity_noise{ 0.03 };

auto params(const Mounts& mounts = {}) -> estimation::NavigationFilterParams
{
  return { .imu_mount = mounts.imu,
    .antenna = mounts.antenna,
    .acceleration = { .white = 0.03, .bias = 0.05, .random_walk = 0.001 },
    .angular_rate = { .white = 0.002, .bias = 0.005, .random_walk = 0.0001 },
    .rtk_fixed = { .deviation = 0.01, .time = 60.0 },
    .rtk_float = { .deviation = 0.2, .time = 120.0 },
    .code_only = { .deviation = 0.7, .time = 300.0 } };
}

auto fix_of(const Moment& moment, const Drive& drive, const Mounts& mounts) -> control::GnssReading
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

auto start_of(const Moment& moment) -> estimation::NavigationStart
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

using ImuErrors = std::function<void(control::RawImuReading&)>;
using FixErrors = std::function<void(control::GnssReading&)>;

// Runs the filter over a drive from `start`, with the readings changed by the error functions.
auto run(const Drive& drive,
  const std::vector<Moment>& moments,
  const estimation::NavigationStart& start,
  const ImuErrors& imu_errors = [](control::RawImuReading&) {},
  const FixErrors& fix_errors = [](control::GnssReading&) {}) -> estimation::NavigationFilter
{
  const Mounts mounts;
  estimation::NavigationFilter filter{ params(mounts), start };
  for (std::size_t index = 1; index < moments.size(); ++index) {
    auto reading = imu_reading(drive, moments[index], mounts);
    imu_errors(reading);
    filter.predict(reading);
    if (index % readings_per_fix == 0) {
      auto fix = fix_of(moments[index], drive, mounts);
      fix_errors(fix);
      filter.correct(fix);
    }
  }
  return filter;
}

auto yaw_of(const Eigen::Matrix3d& attitude) -> double { return std::atan2(attitude(1, 0), attitude(0, 0)); }

}// namespace

TEST_CASE("Navigation filter: with exact readings it follows a drive over hills at the origin of base_link",
  "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 30.0);

  const auto estimate = run(drive, moments, start_of(moments.front())).estimate();

  const auto& truth = moments.back();
  CHECK(estimate.valid_at == Approx(30.0));
  CHECK(estimate.state.x == Approx(truth.position.x()).margin(0.002));
  CHECK(estimate.state.y == Approx(truth.position.y()).margin(0.002));
  CHECK(control::wrap_angle(estimate.state.yaw - yaw_of(truth.attitude)) == Approx(0.0).margin(0.001));
  CHECK(estimate.state.speed == Approx(truth.velocity.head<2>().norm()).margin(0.005));
  CHECK(estimate.position_source == control::PositionSource::rtk_fixed);
}

TEST_CASE("Navigation filter: with no fix the IMU carries the state, and the position becomes less certain",
  "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 5.0);
  const Mounts mounts;
  estimation::NavigationFilter filter{ params(mounts), start_of(moments.front()) };
  const double at_start = filter.estimate().position_standard_deviation();

  for (std::size_t index = 1; index < moments.size(); ++index) {
    filter.predict(imu_reading(drive, moments[index], mounts));
  }

  const auto estimate = filter.estimate();
  CHECK(estimate.state.x == Approx(moments.back().position.x()).margin(0.01));
  CHECK(estimate.state.y == Approx(moments.back().position.y()).margin(0.01));
  CHECK(estimate.position_standard_deviation() > 5.0 * at_start);
}

TEST_CASE("Navigation filter: a reading that is not newer than the state changes nothing", "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 1.0);
  auto filter = run(drive, moments, start_of(moments.front()));
  const auto before = filter.state();
  const auto covariance = filter.covariance();

  filter.predict(imu_reading(drive, moments[50], Mounts{}));

  CHECK(filter.state().time == before.time);
  CHECK(filter.state().position == before.position);
  CHECK(filter.covariance() == covariance);
}

TEST_CASE("Navigation filter: it finds a wrong start heading in the first ten meters", "[navigation_filter]")
{
  const Drive straight{ .yaw = [](double) { return 0.4; },
    .pitch = [](double) { return 0.0; },
    .speed = [](double t) { return std::min(2.0, 0.8 * t); } };
  const auto moments = moments_of(straight, 6.25);
  auto start = start_of(moments.front());
  start.attitude = Eigen::AngleAxisd{ 15.0 * degree, Eigen::Vector3d::UnitZ() } * start.attitude;
  start.yaw_deviation = 15.0 * degree;

  const auto estimate = run(straight, moments, start).estimate();

  REQUIRE(moments.back().position.norm() == Approx(10.0).margin(0.1));
  CHECK(std::abs(control::wrap_angle(estimate.state.yaw - 0.4)) < 2.0 * degree);
}

TEST_CASE("Navigation filter: it finds the bias of the gyro and of the accelerometer while the vehicle turns and tilts",
  "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 60.0);
  const Eigen::Vector3d gyro_bias{ 0.004, -0.003, 0.006 };
  const Eigen::Vector3d accelerometer_bias{ 0.04, 0.05, -0.03 };
  const Eigen::Matrix3d to_unit = Mounts{}.imu.linear().transpose();

  const auto filter = run(drive, moments, start_of(moments.front()), [&](control::RawImuReading& reading) {
    reading.angular_rate += to_unit * gyro_bias;
    reading.specific_force += to_unit * accelerometer_bias;
  });

  CHECK((filter.state().gyro_bias - gyro_bias).norm() < 0.0005);
  CHECK((filter.state().accelerometer_bias - accelerometer_bias).norm() < 0.015);
}

TEST_CASE("Navigation filter: at rest no exact reading shows the heading, so it becomes less certain with the gyro bias",
  "[navigation_filter]")
{
  const auto drive = at_rest();
  const auto moments = moments_of(drive, 60.0);
  const auto start = start_of(moments.front());

  const auto estimate = run(drive, moments, start).estimate();

  const double expected = std::hypot(start.yaw_deviation, params().angular_rate.bias * 60.0);
  CHECK(std::sqrt(estimate.pose_covariance(2, 2)) == Approx(expected).epsilon(0.02));
}

TEST_CASE("Navigation filter: many fixes do not make the position more certain than their correlated error",
  "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 60.0);

  const auto estimate = run(drive, moments, start_of(moments.front())).estimate();

  CHECK(estimate.position_standard_deviation() > 0.008);
  CHECK(estimate.position_standard_deviation() < 0.02);
}

TEST_CASE("Navigation filter: when the fix gets worse the position slowly becomes less certain and does not step",
  "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 60.0);
  auto filter = run(drive, moments, start_of(moments.front()));
  auto fix = fix_of(moments.back(), drive, Mounts{});
  fix.fix = control::GnssFix::rtk_float;
  fix.position_deviation = 0.2;
  fix.x += 0.3;

  filter.correct(fix);

  const auto estimate = filter.estimate();
  CHECK(estimate.state.x == Approx(moments.back().position.x()).margin(0.01));
  CHECK(estimate.position_standard_deviation() < 0.02);
  CHECK(estimate.position_source == control::PositionSource::rtk_float);
}

TEST_CASE("Navigation filter: when the fix gets better the position moves to it", "[navigation_filter]")
{
  const auto drive = at_rest();
  const auto moments = moments_of(drive, 10.0);
  auto start = start_of(moments.front());
  start.position.x() = 0.5;
  start.position_deviation = 0.7;
  auto filter = run(drive, moments, start, [](control::RawImuReading&) {}, [](control::GnssReading& fix) {
    fix.fix = control::GnssFix::code_only;
    fix.position_deviation = 0.7;
    fix.x += 0.5;
  });
  REQUIRE(filter.estimate().state.x == Approx(0.5).margin(0.05));

  filter.correct(fix_of(moments.back(), drive, Mounts{}));

  CHECK(filter.estimate().state.x == Approx(0.0).margin(0.01));
}

TEST_CASE("Navigation filter: a source with no vertical part corrects the horizontal state", "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 30.0);

  const auto estimate = run(drive, moments, start_of(moments.front()), [](control::RawImuReading&) {}, [](control::GnssReading& fix) {
    fix.vertical.reset();
  }).estimate();

  CHECK(estimate.state.x == Approx(moments.back().position.x()).margin(0.005));
  CHECK(estimate.state.y == Approx(moments.back().position.y()).margin(0.005));
}

namespace {

// The errors of one run, as params() states them.
class RandomErrors
{
public:
  explicit RandomErrors(unsigned seed) : random_{ seed }
  {
    const auto model = params();
    gyro_bias_ = model.angular_rate.bias * draw();
    accelerometer_bias_ = model.acceleration.bias * draw();
    offset_ = model.rtk_fixed.deviation * draw();
  }

  auto draw() -> Eigen::Vector3d { return { normal_(random_), normal_(random_), normal_(random_) }; }

  void add_to(control::RawImuReading& reading)
  {
    const auto model = params();
    gyro_bias_ += model.angular_rate.random_walk * std::sqrt(imu_period) * draw();
    accelerometer_bias_ += model.acceleration.random_walk * std::sqrt(imu_period) * draw();
    reading.angular_rate += gyro_bias_ + model.angular_rate.white * draw();
    reading.specific_force += accelerometer_bias_ + model.acceleration.white * draw();
  }

  void add_to(control::GnssReading& fix)
  {
    const auto model = params().rtk_fixed;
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

private:
  std::mt19937 random_;
  std::normal_distribution<double> normal_{ 0.0, 1.0 };
  Eigen::Vector3d gyro_bias_;
  Eigen::Vector3d accelerometer_bias_;
  Eigen::Vector3d offset_;
};

struct MeanSquaredErrors
{
  double pose{};// normalized, over x, y and yaw: 3 on average for a true covariance
  double speed{};// normalized: 1 on average
};

auto mean_normalized_errors(const Drive& drive, double duration, int runs) -> MeanSquaredErrors
{
  const auto moments = moments_of(drive, duration);
  const auto& truth = moments.back();
  MeanSquaredErrors mean;
  for (int index = 0; index < runs; ++index) {
    RandomErrors errors{ static_cast<unsigned>(100 + index) };
    auto start = start_of(moments.front());
    start.position += start.position_deviation * errors.draw();
    start.velocity += start.velocity_deviation * errors.draw();
    const Eigen::Vector3d turn = errors.draw().cwiseProduct(Eigen::Vector3d{ 0.01, 0.01, 0.05 });
    start.attitude = Eigen::AngleAxisd{ turn.norm(), turn.normalized() } * start.attitude;
    const auto estimate = run(
      drive,
      moments,
      start,
      [&](control::RawImuReading& reading) { errors.add_to(reading); },
      [&](control::GnssReading& fix) { errors.add_to(fix); })
                            .estimate();
    const Eigen::Vector3d pose_error{ estimate.state.x - truth.position.x(),
      estimate.state.y - truth.position.y(),
      control::wrap_angle(estimate.state.yaw - yaw_of(truth.attitude)) };
    const double speed_error =
      estimate.state.speed - truth.velocity.head<2>().dot(truth.attitude.col(0).head<2>().normalized());
    mean.pose += pose_error.dot(estimate.pose_covariance.ldlt().solve(pose_error)) / runs;
    mean.speed += speed_error * speed_error / estimate.speed_variance / runs;
  }
  return mean;
}

// The mean of `runs` chi-squared values with `freedom` degrees of freedom stays within this of `freedom`: three
// standard deviations.
auto chi_squared_band(int freedom, int runs) -> double { return 3.0 * std::sqrt(2.0 * freedom / runs); }

}// namespace

TEST_CASE("Navigation filter: the covariance states the true size of the errors on a drive over hills",
  "[navigation_filter][nees]")
{
  constexpr int runs{ 100 };

  const auto mean = mean_normalized_errors(winding(), 20.0, runs);

  CHECK(mean.pose == Approx(3.0).margin(chi_squared_band(3, runs)));
  CHECK(mean.speed == Approx(1.0).margin(chi_squared_band(1, runs)));
}
