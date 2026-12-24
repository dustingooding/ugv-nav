#pragma once

#include <algorithm>
#include <cmath>
#include <format>
#include <string>
#include <vector>

#include "control/angles.hpp"
#include "control/state_estimate.hpp"
#include "recorded_drive.hpp"

// How true an estimate is on a recorded drive, and how true it is to its covariance.
namespace recorded {

// [s] From here on the vehicle has driven far enough for the heading to be aligned.
constexpr double aligned_time{ 10.0 };

struct Errors
{
  double position{};// [m]
  double yaw{};// [rad]
  double speed{};// [m/s]
  double grade{};// of the slope along the heading, rise over run
  double cross_slope{};// to its left
  double trend{};// [1/m]
};

// `start`, `farthest` and `worst_ratio` of several runs are the largest of them.
// The root mean square errors after aligned_time, and the mean normalized errors since the start.
struct Quality
{
  double start{};// [s] the time of the first estimate
  Errors error;
  double pose_ratio{};// 3 for a true covariance
  double speed_ratio{};// 1 for a true covariance
  double slope_ratio{};// 2 for a true covariance
  double farthest{};// [m] the largest error of the position after aligned_time
  double worst_ratio{};// the largest error of the position over its standard deviation
};

class QualityMeter
{
public:
  explicit QualityMeter(const Drive& drive) : drive_{ drive } {}

  void add(const control::StateEstimate& estimate, double now)
  {
    const auto truth = truth_at(estimate.valid_at);
    const Eigen::Vector3d pose_error{ estimate.state.x - truth.x,
      estimate.state.y - truth.y,
      control::wrap_angle(estimate.state.yaw - truth.yaw) };
    const double speed_error = estimate.state.speed - truth.speed;
    if (count_ == 0) { sum_.start = now; }
    ++count_;
    sum_.pose_ratio += pose_error.dot(estimate.pose_covariance.ldlt().solve(pose_error));
    sum_.speed_ratio += speed_error * speed_error / estimate.speed_variance;
    sum_.worst_ratio =
      std::max(sum_.worst_ratio, pose_error.head<2>().norm() / estimate.position_standard_deviation());
    if (estimate.slope) { add_slope(estimate, now); }
    if (now < aligned_time) { return; }
    ++aligned_count_;
    sum_.error.position += pose_error.head<2>().squaredNorm();
    sum_.farthest = std::max(sum_.farthest, pose_error.head<2>().norm());
    sum_.error.yaw += pose_error.z() * pose_error.z();
    sum_.error.speed += speed_error * speed_error;
  }

  // An estimate with no trend counts as one that states a constant slope, which is what the controller takes.
  void add_slope(const control::StateEstimate& estimate, double now)
  {
    const auto& ground = drive_.moments[index_].ground;
    const Eigen::Vector2d error{ estimate.slope->east - ground.slope.east, estimate.slope->north - ground.slope.north };
    sum_.slope_ratio += error.dot(estimate.slope->covariance.ldlt().solve(error));
    if (now < aligned_time) { return; }
    const control::GroundSlope difference{ .east = error.x(), .north = error.y() };
    const double yaw = estimate.state.yaw;
    const double trend = estimate.slope_trend ? estimate.slope_trend->change_per_meter : 0.0;
    sum_.error.grade += difference.along(yaw) * difference.along(yaw);
    sum_.error.cross_slope += difference.across(yaw) * difference.across(yaw);
    sum_.error.trend += (trend - ground.trend.change_per_meter) * (trend - ground.trend.change_per_meter);
  }

  [[nodiscard]] auto empty() const -> bool { return aligned_count_ == 0; }

  [[nodiscard]] auto quality() const -> Quality
  {
    const auto root = [&](double sum) { return std::sqrt(sum / aligned_count_); };
    return { .start = sum_.start,
      .error = { .position = root(sum_.error.position),
        .yaw = root(sum_.error.yaw),
        .speed = root(sum_.error.speed),
        .grade = root(sum_.error.grade),
        .cross_slope = root(sum_.error.cross_slope),
        .trend = root(sum_.error.trend) },
      .pose_ratio = sum_.pose_ratio / count_,
      .speed_ratio = sum_.speed_ratio / count_,
      .slope_ratio = sum_.slope_ratio / count_,
      .farthest = sum_.farthest,
      .worst_ratio = sum_.worst_ratio };
  }

private:
  [[nodiscard]] auto truth_at(double time) -> control::VehicleState
  {
    const auto& moments = drive_.moments;
    while (index_ + 2 < moments.size() and moments[index_ + 1].motion.time <= time) { ++index_; }
    while (index_ > 0 and moments[index_].motion.time > time) { --index_; }
    const auto& before = moments[index_];
    const auto& after = moments[index_ + 1];
    const double part = (time - before.motion.time) / (after.motion.time - before.motion.time);
    return { .x = std::lerp(before.state.x, after.state.x, part),
      .y = std::lerp(before.state.y, after.state.y, part),
      .yaw = before.state.yaw + part * control::wrap_angle(after.state.yaw - before.state.yaw),
      .speed = std::lerp(before.state.speed, after.state.speed, part) };
  }

  const Drive& drive_;
  std::size_t index_{};
  Quality sum_;
  int count_{};
  int aligned_count_{};
};

inline auto mean_of(const std::vector<Quality>& runs) -> Quality
{
  Quality mean;
  const auto count = static_cast<double>(runs.size());
  for (const auto& run : runs) {
    mean.start = std::max(mean.start, run.start);
    mean.farthest = std::max(mean.farthest, run.farthest);
    mean.worst_ratio = std::max(mean.worst_ratio, run.worst_ratio);
    mean.error.position += run.error.position / count;
    mean.error.yaw += run.error.yaw / count;
    mean.error.speed += run.error.speed / count;
    mean.pose_ratio += run.pose_ratio / count;
    mean.speed_ratio += run.speed_ratio / count;
    mean.slope_ratio += run.slope_ratio / count;
    mean.error.grade += run.error.grade / count;
    mean.error.cross_slope += run.error.cross_slope / count;
    mean.error.trend += run.error.trend / count;
  }
  return mean;
}

inline auto describe(const Quality& quality) -> std::string
{
  return std::format("position {:.3f} m, yaw {:.4f} rad, speed {:.3f} m/s, grade {:.4f}, cross slope {:.4f}, trend {:.4f}/m, "
    "normalized {:.1f}, {:.2f} and {:.1f}, farthest {:.1f} m, at most {:.1f} deviations",
    quality.error.position,
    quality.error.yaw,
    quality.error.speed,
    quality.error.grade,
    quality.error.cross_slope,
    quality.error.trend,
    quality.pose_ratio,
    quality.speed_ratio,
    quality.slope_ratio,
    quality.farthest,
    quality.worst_ratio);
}

}// namespace recorded
