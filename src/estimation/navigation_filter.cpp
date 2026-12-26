#include "estimation/navigation_filter.hpp"

#include <algorithm>
#include <cmath>

#include "control/angles.hpp"
#include "control/vehicle_state.hpp"

namespace estimation {

namespace {
  // The first index of each part of the error.
  constexpr int position_at{ 0 };
  constexpr int velocity_at{ 3 };
  constexpr int turn_at{ 6 };
  constexpr int heading_at{ turn_at + 2 };// the vertical part of the turn
  constexpr int gyro_bias_at{ NavigationFilter::gyro_bias_index };
  constexpr int accelerometer_bias_at{ NavigationFilter::accelerometer_bias_index };
  constexpr int gnss_offset_at{ 15 };
  constexpr int compass_bias_at{ 18 };
  constexpr int wheel_scale_at{ 19 };
  constexpr int wheel_slip_at{ 20 };
  constexpr int gyro_scale_at{ 21 };

  using PartJacobian = Eigen::Matrix<double, 3, NavigationFilter::error_size>;
  using RowJacobian = Eigen::Matrix<double, 1, NavigationFilter::error_size>;

  auto square(double value) -> double { return value * value; }

  // The matrix of the cross product: skew(a) * b = a × b.
  auto skew(const Eigen::Vector3d& vector) -> Eigen::Matrix3d
  {
    Eigen::Matrix3d matrix;
    matrix << 0.0, -vector.z(), vector.y(), vector.z(), 0.0, -vector.x(), -vector.y(), vector.x(), 0.0;
    return matrix;
  }

  auto rotation(const Eigen::Vector3d& turn) -> Eigen::Matrix3d
  {
    const double angle = turn.norm();
    if (angle < 1e-12) { return Eigen::Matrix3d::Identity() + skew(turn); }
    return Eigen::AngleAxisd{ angle, turn / angle }.toRotationMatrix();
  }

  auto orthonormal(const Eigen::Matrix3d& attitude) -> Eigen::Matrix3d
  {
    return Eigen::Quaterniond{ attitude }.normalized().toRotationMatrix();
  }

  auto start_variance(const control::ErrorModel& error) -> double
  {
    return square(error.bias) + square(error.markov_deviation);
  }

  // [unit²/s] How fast the variance of a bias grows: its random walk, and the walk that a Gauss-Markov error does over
  // times much shorter than its correlation time.
  auto walk_rate(const control::ErrorModel& error) -> double
  {
    const double markov = error.markov_time > 0.0 ? 2.0 * square(error.markov_deviation) / error.markov_time : 0.0;
    return square(error.random_walk) + markov;
  }

  // [unit²/s] The noise that stands for a scale factor error while the vehicle does one maneuver of this duration: the
  // error keeps its sign over it, and the next one has another sign.
  auto scale_noise(double scale, const Eigen::Vector3d& value) -> Eigen::Matrix3d
  {
    constexpr double maneuver{ 2.0 };// [s]
    return (2.0 * maneuver * square(scale) * value.array().square()).matrix().asDiagonal();
  }

  auto position_source(control::GnssFix fix) -> control::PositionSource
  {
    switch (fix) {
    case control::GnssFix::rtk_fixed:
      return control::PositionSource::rtk_fixed;
    case control::GnssFix::rtk_float:
      return control::PositionSource::rtk_float;
    case control::GnssFix::code_only:
      return control::PositionSource::code_only;
    }
    return control::PositionSource::none;
  }

  // The motion of a point that is fixed to the body, `lever` [m] from the IMU in the axes of base_link, and how it
  // changes with the error of the state.
  struct PointMotion
  {
    Eigen::Vector3d position;
    Eigen::Vector3d velocity;
    PartJacobian position_jacobian{ PartJacobian::Zero() };
    PartJacobian velocity_jacobian{ PartJacobian::Zero() };
  };

  auto motion_of_point(const NavigationState& state, const Eigen::Vector3d& angular_rate, const Eigen::Vector3d& lever)
    -> PointMotion
  {
    const Eigen::Vector3d swing = angular_rate.cross(lever);
    PointMotion point{ .position = state.position + state.attitude * lever,
      .velocity = state.velocity + state.attitude * swing };
    point.position_jacobian.block<3, 3>(0, position_at).setIdentity();
    point.position_jacobian.block<3, 3>(0, turn_at) = -skew(state.attitude * lever);
    point.velocity_jacobian.block<3, 3>(0, velocity_at).setIdentity();
    point.velocity_jacobian.block<3, 3>(0, turn_at) = -skew(state.attitude * swing);
    point.velocity_jacobian.block<3, 3>(0, gyro_bias_at) = state.attitude * skew(lever);
    const Eigen::Vector3d swing_by_yaw_rate = Eigen::Vector3d::UnitZ().cross(lever);
    point.velocity_jacobian.col(gyro_scale_at) = -angular_rate.z() * (state.attitude * swing_by_yaw_rate);
    return point;
  }

  struct SpeedAlong
  {
    double speed{};// [m/s] of base_link along the vehicle
    RowJacobian jacobian{ RowJacobian::Zero() };
  };

  auto speed_of(const NavigationState& state, const Eigen::Vector3d& angular_rate, const Eigen::Vector3d& imu)
    -> SpeedAlong
  {
    const auto base = motion_of_point(state, angular_rate, -imu);
    const Eigen::Vector3d nose = state.attitude.col(0);
    SpeedAlong along{ .speed = nose.dot(base.velocity), .jacobian = nose.transpose() * base.velocity_jacobian };
    along.jacobian.segment<3>(turn_at) += nose.transpose() * skew(base.velocity);
    return along;
  }

  struct Heading
  {
    Eigen::Vector2d forward;// unit vector along the heading
    Eigen::Vector2d left;
    double yaw{};
    RowJacobian jacobian{ RowJacobian::Zero() };// of the yaw
  };

  auto heading_of(const NavigationState& state) -> Heading
  {
    const Eigen::Vector3d nose = state.attitude.col(0);
    const double level_length = nose.head<2>().norm();
    const Eigen::Vector2d forward = nose.head<2>() / level_length;
    Heading heading{ .forward = forward,
      .left = { -forward.y(), forward.x() },
      .yaw = std::atan2(forward.y(), forward.x()) };
    const Eigen::Matrix3d nose_by_turn = -skew(nose);
    heading.jacobian.segment<3>(turn_at) = heading.left.transpose() * nose_by_turn.topRows<2>() / level_length;
    return heading;
  }
}// namespace

NavigationFilter::NavigationFilter(const NavigationFilterParams& params, const NavigationStart& start)
  : params_{ params }, angular_rate_{ start.angular_rate }
{
  const Eigen::Vector3d lever = params.imu_mount.translation();
  state_ = { .time = start.time,
    .position = start.position + start.attitude * lever,
    .velocity = start.velocity + start.attitude * start.angular_rate.cross(lever),
    .attitude = start.attitude };
  const auto set_variance = [&](int part, double variance) {
    covariance_.diagonal().segment<3>(part).setConstant(variance);
  };
  set_variance(position_at, square(start.position_deviation));
  set_variance(velocity_at, square(start.velocity_deviation));
  covariance_.diagonal().segment<3>(turn_at) = Eigen::Vector3d{
    square(start.tilt_deviation), square(start.tilt_deviation), square(start.yaw_deviation)
  };
  set_variance(gyro_bias_at, start_variance(params.angular_rate));
  // The scale factor of the accelerometer turns gravity into a constant error, as a bias.
  set_variance(accelerometer_bias_at,
    start_variance(params.acceleration) + square(params.acceleration.scale * control::standard_gravity));
  covariance_(compass_bias_at, compass_bias_at) = start_variance(params.compass);
  covariance_(wheel_scale_at, wheel_scale_at) = square(params.wheel_scale_deviation);
  covariance_(wheel_slip_at, wheel_slip_at) = square(params.wheel_slip_deviation);
  covariance_(gyro_scale_at, gyro_scale_at) = square(params.angular_rate.scale);
  // The start states the errors of base_link. The IMU moves about it with the error of the attitude.
  Covariance with_turn = Covariance::Identity();
  with_turn.block<3, 3>(position_at, turn_at) = -skew(start.attitude * lever);
  with_turn.block<3, 3>(velocity_at, turn_at) = -skew(start.attitude * start.angular_rate.cross(lever));
  covariance_ = (with_turn * covariance_ * with_turn.transpose()).eval();
}

void NavigationFilter::predict(const control::RawImuReading& reading)
{
  const double dt = reading.stamp - state_.time;
  if (dt <= 0.0) { return; }
  const Eigen::Matrix3d& to_base = params_.imu_mount.linear();
  const Eigen::Vector3d force = to_base * reading.specific_force - state_.accelerometer_bias;
  angular_rate_ = to_base * reading.angular_rate - state_.gyro_bias;
  angular_rate_.z() /= 1.0 + state_.gyro_scale;
  const Eigen::Vector3d turn = angular_rate_ * dt;
  const Eigen::Matrix3d middle_attitude = state_.attitude * rotation(0.5 * turn);
  const Eigen::Vector3d gravity{ 0.0, 0.0, -control::standard_gravity };
  const Eigen::Vector3d acceleration = middle_attitude * force + gravity;

  const Eigen::Matrix3d velocity_by_turn = -dt * skew(middle_attitude * force);
  Covariance transition = Covariance::Identity();
  transition.block<3, 3>(position_at, velocity_at).diagonal().setConstant(dt);
  transition.block<3, 3>(position_at, turn_at) = 0.5 * dt * velocity_by_turn;
  transition.block<3, 3>(position_at, accelerometer_bias_at) = -0.5 * dt * dt * middle_attitude;
  transition.block<3, 3>(velocity_at, turn_at) = velocity_by_turn;
  transition.block<3, 3>(velocity_at, accelerometer_bias_at) = -dt * middle_attitude;
  transition.block<3, 3>(turn_at, gyro_bias_at) = -dt * middle_attitude;
  transition.block<3, 1>(turn_at, gyro_scale_at) = -dt * angular_rate_.z() * middle_attitude.col(2);
  double offset_growth = 0.0;
  if (fix_) {
    const auto& error = correlated_error(*fix_);
    const double keep = std::exp(-dt / error.time);
    transition.block<3, 3>(gnss_offset_at, gnss_offset_at).diagonal().setConstant(keep);
    state_.gnss_offset *= keep;
    offset_growth = square(error.deviation) * (1.0 - keep * keep);
  }

  const double slip_keep = std::exp(-dt / params_.wheel_slip_time);
  transition(wheel_slip_at, wheel_slip_at) = slip_keep;
  state_.wheel_slip *= slip_keep;

  state_.position += state_.velocity * dt + 0.5 * acceleration * dt * dt;
  state_.velocity += acceleration * dt;
  state_.attitude = orthonormal(state_.attitude * rotation(turn));
  state_.time = reading.stamp;

  covariance_ = (transition * covariance_ * transition.transpose()).eval();
  const auto add_variance = [&](int part, double variance) {
    covariance_.diagonal().segment<3>(part).array() += variance;
  };
  add_variance(velocity_at, square(params_.acceleration.white * dt));
  add_variance(turn_at, square(params_.angular_rate.white * dt));
  const Eigen::Vector3d force_of_motion = middle_attitude.transpose() * acceleration;
  covariance_.block<3, 3>(velocity_at, velocity_at) +=
    dt * middle_attitude * scale_noise(params_.acceleration.scale, force_of_motion) * middle_attitude.transpose();
  // The scale about the vertical axis is a state.
  const Eigen::Vector3d tilt_rate{ angular_rate_.x(), angular_rate_.y(), 0.0 };
  covariance_.block<3, 3>(turn_at, turn_at) +=
    dt * middle_attitude * scale_noise(params_.angular_rate.scale, tilt_rate) * middle_attitude.transpose();
  add_variance(gyro_bias_at, walk_rate(params_.angular_rate) * dt);
  add_variance(accelerometer_bias_at, walk_rate(params_.acceleration) * dt);
  add_variance(gnss_offset_at, offset_growth);
  covariance_(compass_bias_at, compass_bias_at) += walk_rate(params_.compass) * dt;
  covariance_(wheel_scale_at, wheel_scale_at) += square(params_.wheel_scale_walk) * dt;
  covariance_(wheel_slip_at, wheel_slip_at) += square(params_.wheel_slip_deviation) * (1.0 - slip_keep * slip_keep);
  if (dt > params_.imu_gap.longest) { widen_for_gap(dt); }
}

void NavigationFilter::widen_for_gap(double duration)
{
  const auto& gap = params_.imu_gap;
  const double yaw = std::min(gap.most_yaw, gap.yaw_rate * duration);
  auto variances = covariance_.diagonal();
  variances.segment<3>(position_at).array() += square(0.5 * gap.acceleration * duration * duration);
  variances.segment<3>(velocity_at).array() += square(gap.acceleration * duration);
  const double tilt_variance = square(gap.tilt_rate * duration);
  variances.segment<3>(turn_at) += Eigen::Vector3d{ tilt_variance, tilt_variance, square(yaw) };
}

void NavigationFilter::correct(const control::GnssReading& fix)
{
  expect_fix(fix.fix);
  const bool with_position = uses_position(fix);
  last_fix_ = state_.time;
  if (with_position) {
    last_position_ = state_.time;
    last_position_fix_ = fix.fix;
  }
  const Eigen::Vector2d position_before = state_.position.head<2>();
  const Eigen::Vector3d lever = params_.antenna - params_.imu_mount.translation();
  const double correlated = correlated_error(fix.fix).deviation;
  // The stated deviation includes the correlated error, which is a state. The rest is the noise of each fix.
  const auto position_variance = [&](double stated) {
    constexpr double least_noise_fraction{ 0.1 };
    return std::max(square(stated) - square(correlated), square(least_noise_fraction * stated));
  };
  const auto correct_with = [&]<int Size>(const Eigen::Vector<double, 2 * Size>& read,
                              const Eigen::Vector<double, 2 * Size>& variance,
                              int first) {
    auto antenna = motion_of_point(state_, angular_rate_, lever);
    antenna.position += state_.gnss_offset;
    antenna.position_jacobian.block<3, 3>(0, gnss_offset_at).setIdentity();
    if (not with_position) {
      apply<Size>(read.template tail<Size>() - antenna.velocity.template segment<Size>(first),
        antenna.velocity_jacobian.template middleRows<Size>(first),
        variance.template tail<Size>());
      return;
    }
    Eigen::Vector<double, 2 * Size> expected;
    expected << antenna.position.template segment<Size>(first), antenna.velocity.template segment<Size>(first);
    Eigen::Matrix<double, 2 * Size, error_size> jacobian;
    jacobian << antenna.position_jacobian.template middleRows<Size>(first),
      antenna.velocity_jacobian.template middleRows<Size>(first);
    apply<2 * Size>(read - expected, jacobian, variance);
  };
  correct_with.template operator()<2>(Eigen::Vector4d{ fix.x, fix.y, fix.velocity_east, fix.velocity_north },
    Eigen::Vector4d{ position_variance(fix.position_deviation),
      position_variance(fix.position_deviation),
      square(fix.velocity_deviation),
      square(fix.velocity_deviation) },
    0);
  if (fix.vertical) {
    correct_with.template operator()<1>(Eigen::Vector2d{ fix.vertical->z, fix.vertical->velocity_up },
      Eigen::Vector2d{ position_variance(fix.vertical->position_deviation), square(fix.vertical->velocity_deviation) },
      2);
  }
  const Eigen::Vector2d moved = state_.position.head<2>() - position_before;
  if (moved.norm() >= params_.least_position_step) { position_steps_ += moved; }
}

// Whether the position of a fix may correct the state. Fixes that agree on another position for the settle time start
// the position again.
auto NavigationFilter::uses_position(const control::GnssReading& fix) -> bool
{
  auto antenna = motion_of_point(state_, angular_rate_, params_.antenna - params_.imu_mount.translation());
  antenna.position += state_.gnss_offset;
  antenna.position_jacobian.block<3, 3>(0, gnss_offset_at).setIdentity();
  const Eigen::Matrix<double, 2, error_size> jacobian = antenna.position_jacobian.topRows<2>();
  const Eigen::Matrix2d expected = jacobian * covariance_ * jacobian.transpose()
                                   + square(fix.position_deviation) * Eigen::Matrix2d::Identity();
  const Eigen::Vector2d offset = Eigen::Vector2d{ fix.x, fix.y } - antenna.position.head<2>();
  const auto& gate = params_.position_gate;
  if (offset.dot(expected.ldlt().solve(offset)) < square(gate.most_deviations)) {
    other_position_.reset();
    return true;
  }
  const bool agrees =
    other_position_ and (offset - other_position_->offset).norm() <= gate.most_deviations * fix.position_deviation;
  if (agrees) {
    other_position_->offset = offset;
  } else {
    other_position_ = OtherPosition{ .offset = offset, .since = state_.time, .settle_time = settle_time_of(fix.fix) };
  }
  if (state_.time - other_position_->since < other_position_->settle_time) {
    ++rejected_fixes_;
    return false;
  }
  constexpr double much_less_certain{ 10.0 };
  restart_position(much_less_certain * offset.norm());
  other_position_.reset();
  ++position_resets_;
  return true;
}

auto NavigationFilter::settle_time_of(control::GnssFix fix) const -> double
{
  const bool fixes_were_out = not last_fix_ or state_.time - *last_fix_ > params_.wheel_aid_after;
  const bool is_better =
    last_position_fix_ and correlated_error(fix).deviation < correlated_error(*last_position_fix_).deviation;
  const auto& gate = params_.position_gate;
  return fixes_were_out or is_better ? gate.short_settle_time : gate.settle_time;
}

// Forgets the horizontal position, and what the correlated error of the fixes has in common with it. The next fix gives
// both again, with no effect on the rest of the state.
void NavigationFilter::restart_position(double deviation)
{
  const auto restart = [&](int part, double part_deviation) {
    covariance_.middleRows<2>(part).setZero();
    covariance_.middleCols<2>(part).setZero();
    covariance_.diagonal().segment<2>(part).setConstant(square(part_deviation));
  };
  restart(position_at, deviation);
  restart(gnss_offset_at, fix_ ? correlated_error(*fix_).deviation : 0.0);
  state_.gnss_offset.head<2>().setZero();
}

// The correlated error starts again with each kind of fix: a float solution and a fixed solution do not share it.
void NavigationFilter::expect_fix(control::GnssFix fix)
{
  if (fix_ == fix) { return; }
  fix_ = fix;
  state_.gnss_offset.setZero();
  covariance_.middleRows<3>(gnss_offset_at).setZero();
  covariance_.middleCols<3>(gnss_offset_at).setZero();
  covariance_.diagonal().segment<3>(gnss_offset_at).setConstant(square(correlated_error(fix).deviation));
}

void NavigationFilter::correct(const Standstill& standstill)
{
  last_standstill_ = state_.time;
  const auto base = motion_of_point(state_, angular_rate_, -params_.imu_mount.translation());
  apply<3>(-base.velocity, base.velocity_jacobian, Eigen::Vector3d::Constant(square(standstill.velocity_deviation)));
  // The gyro reads its bias.
  PartJacobian turn_rate_jacobian = PartJacobian::Zero();
  turn_rate_jacobian.block<3, 3>(0, gyro_bias_at) = -Eigen::Matrix3d::Identity();
  const double variance = square(standstill.turn_rate_deviation) + square(params_.angular_rate.white);
  apply<3>(-angular_rate_, turn_rate_jacobian, Eigen::Vector3d::Constant(variance));
}

void NavigationFilter::correct(const RollingStraight& rolling)
{
  const auto base = motion_of_point(state_, angular_rate_, -params_.imu_mount.translation());
  const Eigen::Vector3d left = state_.attitude.col(1);
  RowJacobian jacobian = left.transpose() * base.velocity_jacobian;
  jacobian.segment<3>(turn_at) += left.transpose() * skew(base.velocity);
  apply<1>(-left.transpose() * base.velocity, jacobian, Eigen::Vector<double, 1>{ square(rolling.lateral_deviation) });
}

void NavigationFilter::correct(const WheelSpeed& wheels)
{
  const auto along = speed_of(state_, angular_rate_, params_.imu_mount.translation());
  const double read_per_speed = 1.0 + state_.wheel_scale + state_.wheel_slip;
  RowJacobian jacobian = read_per_speed * along.jacobian;
  jacobian[wheel_scale_at] = along.speed;
  jacobian[wheel_slip_at] = along.speed;
  const double innovation = wheels.speed - read_per_speed * along.speed;
  const double variance = square(wheels.deviation);
  constexpr double most_deviations{ 3.0 };
  const double innovation_variance = (jacobian * covariance_ * jacobian.transpose()).value() + variance;
  if (square(innovation) > square(most_deviations) * innovation_variance) { return; }

  const bool fixes_come = last_fix_ and state_.time - *last_fix_ <= params_.wheel_aid_after;
  apply<1>(Eigen::Vector<double, 1>{ innovation },
    jacobian,
    Eigen::Vector<double, 1>{ variance },
    fixes_come ? Corrects::only_wheels : Corrects::motion);
  if (not fixes_come) { last_wheel_aid_ = state_.time; }
}

void NavigationFilter::correct(const CompassReading& compass)
{
  const auto heading = heading_of(state_);
  RowJacobian jacobian = heading.jacobian;
  jacobian[compass_bias_at] = 1.0;
  const double innovation = control::wrap_angle(compass.yaw - heading.yaw - state_.compass_bias);
  const double variance = square(compass.deviation);
  apply<1>(
    Eigen::Vector<double, 1>{ innovation }, jacobian, Eigen::Vector<double, 1>{ variance }, Corrects::heading_too);
}

auto NavigationFilter::correlated_error(control::GnssFix fix) const -> const CorrelatedError&
{
  switch (fix) {
  case control::GnssFix::rtk_fixed:
    return params_.rtk_fixed;
  case control::GnssFix::rtk_float:
    return params_.rtk_float;
  case control::GnssFix::code_only:
    break;
  }
  return params_.code_only;
}

auto NavigationFilter::stands_still() const -> bool
{
  constexpr double longest_gap{ 0.1 };// [s] between two standstill readings
  return last_standstill_ and state_.time - *last_standstill_ <= longest_gap;
}

// The Kalman correction. The Joseph form keeps the covariance symmetric and positive, and it is true for any gain.
// Only the compass shows the heading of a vehicle that stands still. The noise of the other readings would make it look
// more certain, so their gain leaves the heading as it is.
template<int Size>
void NavigationFilter::apply(const Eigen::Vector<double, Size>& innovation,
  const Eigen::Matrix<double, Size, error_size>& jacobian,
  const Eigen::Vector<double, Size>& variance,
  Corrects corrects)
{
  const Eigen::Matrix<double, Size, Size> noise = variance.asDiagonal();
  const Eigen::Matrix<double, Size, error_size> shared = jacobian * covariance_;
  const Eigen::Matrix<double, Size, Size> innovation_covariance = shared * jacobian.transpose() + noise;
  Eigen::Matrix<double, error_size, Size> gain = innovation_covariance.ldlt().solve(shared).transpose();
  if (stands_still() and corrects == Corrects::motion) { gain.row(heading_at).setZero(); }
  if (corrects == Corrects::only_wheels) {
    gain.topRows(wheel_scale_at).setZero();
    gain.row(gyro_scale_at).setZero();
  }
  const Eigen::Vector<double, error_size> error = gain * innovation;
  const Eigen::Vector3d turn = error.segment<3>(turn_at);
  state_.position += error.segment<3>(position_at);
  state_.velocity += error.segment<3>(velocity_at);
  state_.attitude = orthonormal(rotation(turn) * state_.attitude);
  state_.gyro_bias += error.segment<3>(gyro_bias_at);
  state_.accelerometer_bias += error.segment<3>(accelerometer_bias_at);
  state_.gnss_offset += error.segment<3>(gnss_offset_at);
  state_.compass_bias += error[compass_bias_at];
  state_.wheel_scale += error[wheel_scale_at];
  state_.wheel_slip += error[wheel_slip_at];
  state_.gyro_scale += error[gyro_scale_at];
  angular_rate_ -= error.segment<3>(gyro_bias_at);
  angular_rate_.z() *= 1.0 - error[gyro_scale_at];

  const Covariance kept = Covariance::Identity() - gain * jacobian;
  covariance_ = (kept * covariance_ * kept.transpose() + gain * noise * gain.transpose()).eval();
  covariance_ = (0.5 * (covariance_ + covariance_.transpose())).eval();
}

auto NavigationFilter::base_link() const -> BaseLinkState
{
  const auto base = motion_of_point(state_, angular_rate_, -params_.imu_mount.translation());
  Eigen::Matrix<double, 6, error_size> jacobian = Eigen::Matrix<double, 6, error_size>::Zero();
  jacobian.block<3, 3>(0, turn_at).setIdentity();
  jacobian.bottomRows<3>() = base.velocity_jacobian;
  return { .attitude = state_.attitude,
    .velocity = base.velocity,
    .angular_rate = angular_rate_,
    .covariance = jacobian * covariance_ * jacobian.transpose(),
    .angular_rate_deviation = std::sqrt(covariance_.diagonal().segment<3>(gyro_bias_at).maxCoeff()) };
}

auto NavigationFilter::estimate() const -> control::StateEstimate
{
  const auto base = motion_of_point(state_, angular_rate_, -params_.imu_mount.translation());
  const auto heading = heading_of(state_);
  const auto along = speed_of(state_, angular_rate_, params_.imu_mount.translation());
  Eigen::Matrix<double, 3, error_size> pose_jacobian;
  pose_jacobian << base.position_jacobian.topRows<2>(), heading.jacobian;

  control::StateEstimate estimate;
  estimate.valid_at = state_.time;
  estimate.state = { .x = base.position.x(),
    .y = base.position.y(),
    .yaw = heading.yaw,
    .speed = along.speed };
  estimate.pose_covariance = pose_jacobian * covariance_ * pose_jacobian.transpose();
  estimate.speed_variance = (along.jacobian * covariance_ * along.jacobian.transpose()).value();
  estimate.wheel_scale = control::WheelScale{ .error = state_.wheel_scale,
    .deviation = std::sqrt(covariance_(wheel_scale_at, wheel_scale_at)) };
  constexpr double longest_aid{ 1.0 };// [s] after the last wheel speed that corrected the motion
  const bool aid_is_newer = last_wheel_aid_ and (not last_fix_ or *last_wheel_aid_ > *last_fix_);
  estimate.wheels_aid = aid_is_newer and state_.time - *last_wheel_aid_ <= longest_aid;
  // Before the first fix, the start gives the position.
  const auto aided_by = [&](const std::optional<double>& last) {
    const bool ends = last and state_.time - *last > params_.wheel_aid_after;
    return ends ? control::EstimateStatus::dead_reckoning : control::EstimateStatus::aligned;
  };
  const double yaw_variance = estimate.pose_covariance(2, 2);
  const bool heading_known = yaw_variance <= square(params_.most_yaw_deviation);
  const bool speed_known = estimate.speed_variance <= square(params_.most_speed_deviation);
  estimate.status = { .position = aided_by(last_position_),
    .heading = yaw_variance <= square(params_.aligned_yaw_deviation) ? control::EstimateStatus::aligned
                                                                     : control::EstimateStatus::initializing,
    .speed = estimate.wheels_aid ? control::EstimateStatus::aligned : aided_by(last_fix_) };
  if (not heading_known) { estimate.status.heading = control::EstimateStatus::invalid; }
  if (not speed_known) { estimate.status.speed = control::EstimateStatus::invalid; }
  estimate.rejected_fixes = rejected_fixes_;
  estimate.position_resets = position_resets_;
  estimate.odom_to_map.translation = position_steps_;
  if (fix_) { estimate.position_source = position_source(*fix_); }
  return estimate;
}

}// namespace estimation
