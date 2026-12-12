#pragma once

#include <algorithm>

namespace control {

struct RecoveryGovernorParams
{
  double deadband{ 1.0 };// [m] a vehicle within this distance of the path is on it
  double distance{ 4.0 };// [m] past the deadband, the distance over which the speed decreases to speed_floor
  double speed_floor{ 0.15 };// fraction of the profiled speed at full cross-track error

  auto operator==(const RecoveryGovernorParams&) const -> bool = default;
};

// Sets the fraction of the profiled speed for the plan from the cross-track error. Past the deadband the fraction
// decreases as the cross-track error increases. It reaches speed_floor at distance past the deadband. Thus a vehicle that
// slid off its path rejoins slowly. A distance of zero keeps the full speed. The governor keeps whether the last
// cross-track error put the speed at its floor.
class RecoveryGovernor
{
public:
  explicit RecoveryGovernor(const RecoveryGovernorParams& params) : params_{ params } {}

  auto govern(double cross_track) -> double
  {
    at_floor_ = false;
    if (cross_track <= params_.deadband or params_.distance <= 0.0) { return 1.0; }
    const double excess = std::min(1.0, (cross_track - params_.deadband) / params_.distance);
    at_floor_ = excess >= 1.0;
    return 1.0 - excess * (1.0 - params_.speed_floor);
  }

  [[nodiscard]] auto at_floor() const -> bool { return at_floor_; }
  void reset() { at_floor_ = false; }

private:
  RecoveryGovernorParams params_;
  bool at_floor_{ false };
};

}// namespace control
