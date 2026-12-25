#pragma once

#include <optional>
#include <vector>

#include "mavlink_link/codec.hpp"
#include "sim/gnss_receiver.hpp"

namespace sim {

// The errors of the solution of the simulated autopilot [standard deviations].
struct AutopilotSolutionNoise
{
  double position{};// [m] of each horizontal axis
  double speed{};// [m/s]
  double yaw{};// [rad]
};

// What the simulated autopilot says of its receiver and its navigation filter. The solution itself is the truth with
// the noise of the simulation, also in an outage: the health does not make it drift.
// - The receiver has a fixed RTK solution, and states the noise of the solution, but no less than a real receiver does.
// - Without fixes, the flags fall as those of EKF3 do on ArduRover.
class AutopilotFilterHealth
{
public:
  struct Report
  {
    mavlink_link::FilterStatusSample filter;
    mavlink_link::GnssStatusSample gnss;
    double fix_time{};// [s] true time of the last fix
  };

  // An outage of the receiver. The other faults have no model here: false.
  auto add_fault(const GnssFault& fault) -> bool;
  [[nodiscard]] auto at(double time, const AutopilotSolutionNoise& noise) const -> Report;
  void reset() { outages_.clear(); }

private:
  std::vector<GnssFault> outages_;
};

}// namespace sim
