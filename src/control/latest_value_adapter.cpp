#include "control/latest_value_adapter.hpp"

#include <cmath>

namespace control {

namespace {
  auto position_source(GnssFix fix) -> PositionSource
  {
    switch (fix) {
    case GnssFix::rtk_fixed:
      return PositionSource::rtk_fixed;
    case GnssFix::rtk_float:
      return PositionSource::rtk_float;
    case GnssFix::code_only:
      return PositionSource::code_only;
    }
    return PositionSource::none;
  }
}// namespace

void LatestValueAdapter::receive(const GnssReading& reading)
{
  if (not latest_ or reading.stamp >= latest_->stamp) { latest_ = reading; }
}

auto LatestValueAdapter::estimate(const Reading& heading, std::optional<double> yaw_rate) const
  -> std::optional<StateEstimate>
{
  if (not latest_) { return std::nullopt; }
  const auto& fix = *latest_;
  const double yaw = heading.value;
  const Eigen::Vector2d forward{ std::cos(yaw), std::sin(yaw) };
  const Eigen::Vector2d lever = Eigen::Rotation2Dd{ yaw } * antenna_;
  // The change of the lever arm with the heading, and the antenna's velocity per unit of yaw rate.
  const Eigen::Vector2d lever_turn{ -lever.y(), lever.x() };

  const Eigen::Vector2d position = Eigen::Vector2d{ fix.x, fix.y } - lever;
  const Eigen::Vector2d velocity =
    Eigen::Vector2d{ fix.velocity_east, fix.velocity_north } - yaw_rate.value_or(0.0) * lever_turn;
  const Eigen::Vector2d left{ -forward.y(), forward.x() };

  StateEstimate estimate;
  estimate.valid_at = fix.stamp;
  estimate.state = { .x = position.x(), .y = position.y(), .yaw = yaw, .speed = velocity.dot(forward) };

  const double position_variance = fix.position_deviation * fix.position_deviation;
  const double heading_variance = heading.standard_deviation * heading.standard_deviation;
  estimate.pose_covariance.topLeftCorner<2, 2>() =
    position_variance * Eigen::Matrix2d::Identity() + heading_variance * lever_turn * lever_turn.transpose();
  const Eigen::Vector2d position_with_heading = -heading_variance * lever_turn;
  estimate.pose_covariance.block<2, 1>(0, 2) = position_with_heading;
  estimate.pose_covariance.block<1, 2>(2, 0) = position_with_heading.transpose();
  estimate.pose_covariance(2, 2) = heading_variance;

  const double lateral_speed = velocity.dot(left);
  estimate.speed_variance =
    fix.velocity_deviation * fix.velocity_deviation + lateral_speed * lateral_speed * heading_variance;
  estimate.status = {
    .position = EstimateStatus::aligned, .heading = EstimateStatus::aligned, .speed = EstimateStatus::aligned
  };
  estimate.position_source = position_source(fix.fix);
  return estimate;
}

}// namespace control
