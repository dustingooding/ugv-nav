#pragma once

#include <optional>

#include <Eigen/Geometry>

#include "control/gnss_reading.hpp"
#include "control/state_estimate.hpp"

namespace control {

// The plainest producer of the estimate: the newest GNSS fix, taken to base_link with the heading, and no filter. It
// gives the estimate for the time of the fix and does not predict it forward. It shows what a filter must improve on.
class LatestValueAdapter
{
public:
  // `antenna`: the pose of the GNSS antenna in base_link.
  explicit LatestValueAdapter(const Eigen::Isometry3d& antenna) : antenna_{ antenna.translation().head<2>() } {}

  // Keeps the fix when it is newer than the one kept.
  void receive(const GnssReading& reading);

  // The estimate from the newest fix and `heading`. `yaw_rate` [rad/s], when known, removes the antenna's motion from
  // the turn. Empty before the first fix.
  [[nodiscard]] auto estimate(const Reading& heading, std::optional<double> yaw_rate) const
    -> std::optional<StateEstimate>;

  void reset() { latest_.reset(); }

private:
  Eigen::Vector2d antenna_;
  std::optional<GnssReading> latest_;
};

}// namespace control
