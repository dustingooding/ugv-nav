#include "control/slip_angle.hpp"

#include <algorithm>
#include <cmath>

#include "control/chassis.hpp"
#include "control/vehicle_body.hpp"

namespace control {

namespace {
  // The part of `loss` against the direction of `wanted`.
  auto against(double wanted, double loss) -> double { return wanted < 0.0 ? -loss : loss; }
}// namespace

auto linear_slip_angles(const AxleGripLayout& vehicle, double cornering_stiffness, const ImuReading& imu) -> SlipAngles
{
  // An axle with less than this part of the weight is about to lift, and its slip angle shows nothing.
  constexpr double least_load_share{ 0.05 };
  const double along = imu.longitudinal_acceleration - imu.longitudinal_gravity;
  const double across = imu.lateral_acceleration - imu.lateral_gravity;
  const auto shares = axle_shares(vehicle, along, standard_gravity);
  const auto angle = [&](const AxleShare& axle) {
    const double force = axle.lateral * across + axle.yaw * imu.yaw_acceleration;
    const double load = axle.load * imu.normal_gravity + axle.load_transfer * standard_gravity * along;
    return force / (cornering_stiffness * std::max(load, least_load_share * standard_gravity));
  };
  return { .front = angle(shares.front), .rear = angle(shares.rear) };
}

void SlipAngleAllowance::update(const AxleGripLayout& vehicle, const ImuReading& imu, double speed, double elapsed)
{
  if (params_.cornering_stiffness <= 0.0 or elapsed <= 0.0) { return; }
  const auto angles = linear_slip_angles(vehicle, params_.cornering_stiffness, imu);
  const double turn_per_angle = speed / wheelbase(vehicle.axles);
  yaw_rate_loss_ = turn_per_angle * (angles.front - angles.rear);
  yaw_rate_mismatch_ =
    std::abs(turn_per_angle) * params_.axle_mismatch * std::max(std::abs(angles.front), std::abs(angles.rear));
  const double side_speed = speed * angles.rear;
  const double before = side_speed_.value_or(side_speed);
  side_speed_ = before + (side_speed - before) * elapsed / (std::max(0.0, params_.change_time_constant) + elapsed);
  lateral_loss_ = (*side_speed_ - before) / elapsed;
}

void SlipAngleAllowance::reset()
{
  side_speed_.reset();
  yaw_rate_loss_ = 0.0;
  yaw_rate_mismatch_ = 0.0;
  lateral_loss_ = 0.0;
}

auto SlipAngleAllowance::yaw_rate(double steered) const -> double
{
  return largest_factor() * std::max(0.0, against(steered, yaw_rate_loss_) + yaw_rate_mismatch_);
}

auto SlipAngleAllowance::lateral_acceleration(double demanded) const -> double
{
  return largest_factor() * std::max(0.0, against(demanded, lateral_loss_));
}

auto SlipAngleAllowance::largest_factor() const -> double
{
  constexpr double least_stiffness_share{ 0.1 };
  return params_.margin / std::max(least_stiffness_share, 1.0 - params_.cornering_stiffness_tolerance);
}

}// namespace control
