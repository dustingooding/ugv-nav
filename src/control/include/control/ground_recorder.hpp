#pragma once

#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "control/disturbance_estimator.hpp"
#include "control/grip_estimator.hpp"
#include "costmap/costmap.hpp"
#include "costmap/learned_ground.hpp"

namespace control {

// What the controller measured of the ground in one control cycle.
struct GroundReadings
{
  std::optional<GripReading> grip{};
  std::optional<ResistanceReading> resistance{};
};

struct GroundRecorderParams
{
  double stretch{ 0.5 };// [m] of drive that gives one reading of each kind
  // [m] The least standard deviation of the position that a reading states. A reading states the standard deviation of
  // the estimate when it is larger.
  double position_tolerance{ 0.05 };
  double nominal_grip{ std::numeric_limits<double>::infinity() };// [m/s²] the vehicle's grip on good ground, μ·g
  double rolling_load{ 0.0 };// [m/s²] the vehicle's rolling resistance on good ground, C_rr·g. Zero: no drag reading.
  double jump{ 5.0 };// [m] a step of the position this long or longer starts a new pass

  auto operator==(const GroundRecorderParams&) const -> bool = default;
};

// Turns what the controller measures of the ground into readings for the planner's map (costmap::GroundReading), as
// multipliers of the vehicle's own grip and rolling resistance. It holds no map.
// - Over each stretch of drive, it keeps the best reading of each kind: the grip measurement and the road load of the
//   least tolerance, and the highest least grip. Each reading keeps the pose where the vehicle measured it.
// - The stretches are numbered in order. A jump of the position or a reset skips a number, so the planner sees a new
//   pass (see costmap::LearnedGround).
class GroundRecorder
{
public:
  explicit GroundRecorder(GroundRecorderParams params) : params_{ params } {}

  // `position_deviation` [m] is the standard deviation of the estimate of `pose`.
  void observe(const costmap::Pose& pose,
    double position_deviation,
    const std::optional<GripReading>& grip,
    const std::optional<ResistanceReading>& resistance);
  // The readings of the stretches that ended since the last call.
  auto take() -> std::vector<costmap::GroundReading>;
  // Drops the stretch in progress, for example when the vehicle starts again elsewhere.
  void reset();
  [[nodiscard]] auto params() const -> const GroundRecorderParams& { return params_; }

private:
  void end_stretch();
  [[nodiscard]] auto reading_of(const costmap::Pose& pose,
    double position_deviation,
    costmap::GroundProperty property,
    double value,
    double tolerance,
    bool least) const -> costmap::GroundReading;

  GroundRecorderParams params_;
  std::uint64_t sequence_{ 1 };
  std::optional<costmap::Pose> last_pose_;
  double driven_{};// [m] in the stretch in progress
  std::optional<costmap::GroundReading> measured_grip_;
  std::optional<costmap::GroundReading> least_grip_;
  std::optional<costmap::GroundReading> drag_;
  std::vector<costmap::GroundReading> finished_;
};

}// namespace control
