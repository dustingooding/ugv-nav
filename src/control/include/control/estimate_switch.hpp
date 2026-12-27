#pragma once

#include <optional>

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
// - The navigation filter fails when it gives no newer estimate, or when it gives no usable position, heading or speed.
// - The backup is healthy when its fixes and its sensors keep its position, heading and speed aligned. It is not in a
//   GNSS outage, so an outage makes no switch. A backup that falls silent together with the filter is not healthy.
// - The backup stays in use until the vehicle stands and the navigation filter works again.
// - `odom` goes on through a switch: the pose in it does not step, and the difference between the two producers goes into
//   odom_to_map.
class EstimateSwitch
{
public:
  explicit EstimateSwitch(const EstimateSwitchParams& params = {}) : params_{ params } {}

  // The estimate for the control cycle at `time` [s], from the newest one of each producer. Empty: it has none.
  auto choose(const std::optional<StateEstimate>& filter, const std::optional<StateEstimate>& backup, double time)
    -> std::optional<StateEstimate>;
  [[nodiscard]] auto uses_backup() const -> bool { return uses_backup_; }
  void reset();

private:
  // When a producer last gave a newer estimate.
  struct Freshness
  {
    double valid_at{};// [s] of the newest estimate
    double seen_at{};// [s] the time of the first cycle that had it
  };

  void watch(std::optional<Freshness>& freshness, const std::optional<StateEstimate>& estimate, double time) const;
  [[nodiscard]] auto speaks(const std::optional<Freshness>& freshness, double time) const -> bool;
  [[nodiscard]] auto stands(const StateEstimate& estimate) const -> bool;
  // Joins the `odom` of the producer of `estimate` to the one of the last estimate given.
  void join_odom(const StateEstimate& estimate);

  EstimateSwitchParams params_;
  std::optional<Freshness> filter_;
  std::optional<Freshness> backup_;
  std::optional<StateEstimate> last_;// the last estimate given
  FrameTransform producer_odom_{};// where the `odom` of the producer in use lies in the one given
  bool uses_backup_{ false };
};

}// namespace control
