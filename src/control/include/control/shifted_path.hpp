#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "control/frame_transform.hpp"
#include "control/path.hpp"
#include "control/path_shift.hpp"
#include "control/speed_profile.hpp"
#include "control/zone_guard.hpp"
#include "costmap/costmap.hpp"

namespace control {

// The path that a vehicle drives when it follows a part of its designated path with a shift. Two distances count:
// - designated: along the designated path, as the progress of a route counts it,
// - driven: along the path of the vehicle. In a turn, the way beside the path is longer or shorter.
class ShiftedPath
{
public:
  // From `start` to `end` [m] along `designated` (not wrapped, so a closed path can go on over its seam). An open path
  // ends at its last point. Empty when the shift is past the center of a turn: the vehicle would drive backward there.
  static auto along(const Path& designated, const PathShift& shift, double start, double end) -> std::optional<ShiftedPath>;

  // An open path without knots. It starts at driven distance 0.
  [[nodiscard]] auto path() const -> const Path& { return path_; }
  [[nodiscard]] auto designated_distance(double driven) const -> double;
  [[nodiscard]] auto driven_distance(double designated) const -> double;

private:
  ShiftedPath(Path path, std::vector<double> designated) : path_{ std::move(path) }, designated_{ std::move(designated) } {}

  Path path_;
  std::vector<double> designated_;// [m] at each point of path_
};

// What a shift must be clear of. The checks are for ground beside the path. Where the shift is zero, the checks of the
// path itself count, and not these.
struct ShiftChecks
{
  const costmap::Costmap* local_costmap{};// in `odom`; null: no check of the ground
  FrameTransform map_to_odom{};
  const ZoneGuard* zones{};// null: no zones
  double zone_margin{};// [m] between the outline and a zone
  SpeedProfileParams profile{};// with what the vehicle learned of the ground
  double speed{};// [m/s] of the vehicle at the start of the shifted path
};

// - tight_turn: a turn that the vehicle cannot make at any speed.
// - lethal_ground: the outline covers ground that the local map calls lethal, whatever the confidence, because no
//   planner checked the ground beside the path.
// - off_map: the outline leaves the local map, so nobody knows the ground.
// - zone: the outline comes closer to a zone than the margin.
// - impasse: a slope or heavy ground on which the vehicle, once it is at rest, cannot start or hold.
// - too_fast: with the planned braking, the vehicle cannot slow enough for a turn or a slope ahead.
enum class ShiftProblemKind { tight_turn, lethal_ground, off_map, zone, impasse, too_fast };

struct ShiftProblem
{
  double distance{};// [m] along the designated path
  ShiftProblemKind kind{};
};

// What keeps the vehicle from driving `shift` from `start` to `end` [m] along `designated`, or empty when it can.
auto problem_of(const Path& designated, const PathShift& shift, double start, double end, const ShiftChecks& checks)
  -> std::optional<ShiftProblem>;

}// namespace control
