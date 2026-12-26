#pragma once

#include <cstdint>
#include <optional>

#include "control/sensor_spec.hpp"
#include "control/state_estimate.hpp"
#include "control/vehicle_state.hpp"
#include "sim/sensor_errors.hpp"

namespace sim {

// Stands in for the navigation filter of the autopilot (EKF3) in a direct drive, where the simulation has no autopilot:
// the backup of the vehicle's own filter. Its solution is the true state with errors of its own, which wander over
// seconds, or as slowly as those of the receiver when they are larger. Their size follows from the receiver and the
// compass of the sensor set. They do not depend on the errors that the vehicle's filter has. It arrives as telemetry does.
// - It uses the same sensors as the vehicle's filter, because all of them come through the autopilot. Without fixes its
//   status falls as that of the autopilot does, but the solution does not drift. Without the IMU it gives no solution.
// - It does not follow a jump of the fixes.
class AutopilotFilter
{
public:
  AutopilotFilter(const control::SensorSet& sensors, std::uint32_t seed);

  // A fix came at `time` [s].
  void receive_fix(double time) { last_fix_ = time; }
  // The true state, each control cycle in which the IMU speaks.
  void update(const control::VehicleState& truth, double time);
  // The newest solution that arrived by `time`. Empty before the first one.
  auto estimate(double time) -> std::optional<control::StateEstimate>;

private:
  [[nodiscard]] auto status_at(double time) const -> control::EstimateStatus;

  control::ErrorModel position_errors_;
  control::ErrorModel heading_errors_;
  control::ErrorModel speed_errors_;
  ErrorProcess east_;
  ErrorProcess north_;
  ErrorProcess heading_;
  ErrorProcess speed_;
  SampleStream<control::StateEstimate> stream_;
  std::optional<double> last_sample_;
  std::optional<double> last_fix_;
  std::optional<control::StateEstimate> latest_;
};

}// namespace sim
