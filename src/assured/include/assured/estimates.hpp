#pragma once

#include <cstdint>

namespace assured {

// A state estimate, as the proven rules see it (assured-estimates.ads). Each member can hold any bits.
struct EstimateStatuses
{
  // 0 initializing, 1 aligned, 2 dead reckoning, all others invalid
  std::uint64_t position{};
  std::uint64_t heading{};
  std::uint64_t speed{};

  auto operator==(const EstimateStatuses&) const -> bool = default;
};

struct Estimate
{
  std::uint64_t present{};// 1, or there is no estimate
  double valid_at{};// [s]
  double x{};
  double y{};
  double yaw{};
  double speed{};
  double odom_x{};// where odom lies in map
  double odom_y{};
  double odom_yaw{};
  double x_variance{};// of the position
  double y_variance{};
  double covariance{};
  EstimateStatuses statuses{};// as the producer states them
};

// When a producer last gave a newer estimate. The times are the raw bits of a double.
struct Freshness
{
  std::uint64_t seen{};// 1, or there was none
  std::uint64_t valid_at{};
  std::uint64_t seen_at{};

  auto operator==(const Freshness&) const -> bool = default;
};

namespace c_interface {
// The record of assured-estimates.ads: a number goes in as its raw bits.
struct RawEstimate
{
  std::uint64_t present, valid_at, x, y, yaw, speed, odom_x, odom_y, odom_yaw, x_variance, y_variance, covariance;
  EstimateStatuses statuses;
};
}// namespace c_interface

}// namespace assured
