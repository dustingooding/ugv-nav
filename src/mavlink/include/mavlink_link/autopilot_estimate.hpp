#pragma once

#include <optional>

#include <Eigen/Core>

#include "control/state_estimate.hpp"
#include "mavlink_link/autopilot_clock.hpp"
#include "mavlink_link/telemetry_receiver.hpp"

namespace mavlink_link {

// What ArduRover does not send, and the settings of its filter that the adapter needs. The deviations are start values
// for system identification.
struct AutopilotEstimateSettings
{
  double heading_deviation{ 0.05 };// [rad] no message has the deviation of the yaw
  double slope_deviation{ 0.01 };// rise over run, of the ground slope from the attitude
  // The innovation gates [standard deviations]: EK3_POS_I_GATE, EK3_VEL_I_GATE and EK3_YAW_I_GATE of ArduRover.
  double position_gate{ 5.0 };
  double velocity_gate{ 5.0 };
  double heading_gate{ 3.0 };
  // [s] Without a used fix for this time, the position is dead reckoning. The filter itself calls its position good for
  // 7 s more (posRetryTimeNoVel_ms).
  double gnss_timeout{ 1.0 };
  double status_timeout{ 2.0 };// [s] a report on the filter that is older than this does not count
  // [m/s²] The error of the acceleration that moves the filter without a fix: a tilt error of 0.02 rad.
  double drift_acceleration{ 0.2 };
  double least_step{ 0.2 };// [m] a jump of the position that is larger than this is a step

  auto operator==(const AutopilotEstimateSettings&) const -> bool = default;
};

// Gives the solution of the autopilot's navigation filter (EKF3) as a StateEstimate.
//
// ArduPilot sends no covariance of its filter. The variances of EKF_STATUS_REPORT are innovation test ratios: 1 is an
// innovation at the gate, where the filter rejects the reading. So the adapter builds the covariance:
// - While the filter uses the fixes, the deviation is the accuracy that the receiver states in GPS_RAW_INT. When an
//   innovation is larger than one deviation, the stated deviation grows in proportion.
// - From the last used fix on, the deviation grows with the speed deviation and drift_acceleration.
// - The heading has a declared deviation, which the compass ratio widens in the same way.
class AutopilotEstimateAdapter
{
public:
  explicit AutopilotEstimateAdapter(AutopilotEstimateSettings settings = {}) : settings_{ settings } {}

  // The estimate of the latest telemetry, for its local time. Empty before the first position and attitude, and before
  // `clock` has an answer.
  auto update(const CompanionMeasurement& measurement, const AutopilotClock& clock)
    -> std::optional<control::StateEstimate>;
  [[nodiscard]] auto settings() const -> const AutopilotEstimateSettings& { return settings_; }
  void reset();

private:
  // The last solution that a fix corrected.
  struct Aiding
  {
    double fix_at{};// [s] the time of the fix, on the clock of the autopilot
    double position_deviation{};// [m]
    double speed_deviation{};// [m/s]
  };
  struct Solution
  {
    double time{};// [s] on the clock of the autopilot
    Eigen::Vector2d position{ Eigen::Vector2d::Zero() };// [m] east and north
    Eigen::Vector2d velocity{ Eigen::Vector2d::Zero() };// [m/s]
  };

  void watch_aiding(const CompanionMeasurement& measurement, const FilterStatusSample& filter);
  void watch_steps(const Solution& solution);
  // [s] Since the last used fix at `time`, when that is longer than the timeout.
  [[nodiscard]] auto unaided_time(double time) const -> std::optional<double>;

  AutopilotEstimateSettings settings_;
  std::optional<Aiding> aiding_;
  std::optional<Solution> last_solution_;
  Eigen::Vector2d position_steps_{ Eigen::Vector2d::Zero() };
  int position_resets_{};
};

}// namespace mavlink_link
