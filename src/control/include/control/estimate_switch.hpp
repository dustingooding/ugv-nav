#pragma once

#include <optional>

#include "assured/estimate_switch.hpp"
#include "control/frame_transform.hpp"
#include "control/state_estimate.hpp"

namespace control {

struct EstimateSwitchParams
{
  // [s] A producer that gives no newer estimate for this time has failed. It is shorter than the time after which the
  // control runtime stops the vehicle.
  double silence{ 0.1 };
  double rest_speed{ 0.1 };// [m/s] below this speed the vehicle stands

  auto operator==(const EstimateSwitchParams&) const -> bool = default;
};

// Gives the control side one estimate from two producers: the navigation filter of the vehicle, and the filter of the
// autopilot as its backup.
// - The estimate is that of the navigation filter. When that filter fails and the backup is healthy, it is the backup's.
// - The navigation filter fails when it gives no later estimate, or when it gives no usable position, heading or speed. A
//   value that is not a finite number is not usable.
// - The backup is healthy when its fixes and its sensors keep its position, heading and speed aligned. It is not in a
//   GNSS outage, so an outage makes no switch. A backup that falls silent together with the filter is not healthy.
// - The backup stays in use until the vehicle stands and the navigation filter works again. A backup that is silent or has
//   no usable speed does not have to say that the vehicle stands.
// - The time of the producer that is not in use can restart, so it works again after a time that was too far ahead.
// - `odom` goes on through a switch: the pose in it does not step, and the difference between the two producers goes into
//   odom_to_map.
// The choice is in Ada. assured-estimate_switch.ads states its rules as a contract, which GNATprove proves.
class EstimateSwitch
{
public:
  explicit EstimateSwitch(const EstimateSwitchParams& params = {}) : params_{ params } {}

  // The estimate for the control cycle at `time` [s], from the newest one of each producer. Empty: it has none.
  auto choose(const std::optional<StateEstimate>& filter, const std::optional<StateEstimate>& backup, double time)
    -> std::optional<StateEstimate>;
  [[nodiscard]] auto uses_backup() const -> bool { return state_.uses_backup == 1; }
  void reset();

private:
  // Joins the `odom` of the producer of `estimate` to the one of the last estimate given.
  void join_odom(const StateEstimate& estimate);

  EstimateSwitchParams params_;
  assured::SwitchState state_{};
  std::optional<StateEstimate> last_;// the last usable estimate given
  FrameTransform producer_odom_{};// where the `odom` of the producer in use lies in the one given
};

}// namespace control
