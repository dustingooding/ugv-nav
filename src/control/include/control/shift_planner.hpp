#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "control/frame_transform.hpp"
#include "control/ground_costmap.hpp"
#include "control/path_shift.hpp"
#include "control/reference.hpp"
#include "control/shifted_path.hpp"
#include "control/vehicle_state.hpp"
#include "control/zone_guard.hpp"
#include "costmap/costmap.hpp"

namespace control {

// How the vehicle takes cheaper ground beside its designated path (see ShiftPlanner).
struct ShiftParams
{
  bool enabled{ false };
  double most_offset{ 0.0 };// [m] of base_link to each side of the path. Zero: the vehicle stays on its path.
  // At a required waypoint, the shift is within this share of the waypoint tolerance. The rest is for the path error.
  double waypoint_share{ 0.5 };
  // The vehicle leaves its path only when it found ground there whose grip is lower, or whose drag is higher, than those
  // of its map by this share.
  double worse_than_planned{ 0.15 };
  double least_confidence{ 0.5 };// of the ground beside the path
  double least_gain{ 200.0 };// [cost · m] see ShiftChoiceParams
  double offset_price{ 2.0 };// see ShiftChoiceParams
  double look_beyond{ 10.0 };// [m] past the ground that the local map covers (see ShiftChoiceParams)
  // The share of the comfort limit on lateral acceleration that the shift takes at cruise speed.
  double bend_share{ 0.8 };
  double steepest{ 0.25 };// [m/m] the most slope of the shift against the path
  double interval{ 0.5 };// [s] between two choices

  auto operator==(const ShiftParams&) const -> bool = default;
};

// What the shift planner knows in a control cycle.
struct ShiftSituation
{
  const Course& course;// the designated course
  double progress{};// [m] of the vehicle along it, wrapped on a closed course
  double time{};// [s]
  double speed{};// [m/s]
  // Whether the vehicle can take another shift now. Without it, it keeps the one that it has.
  bool may_change{};
  const costmap::Costmap* local_costmap{};// in `odom`, around the vehicle
  const HeadingSurcharge* heading_surcharge{};// for poses in `odom`; null or empty: none
  FrameTransform map_to_odom{};
  const ZoneGuard& zones;// checked for the designated course
  double zone_margin{};// [m]
  std::optional<FoundGround> found_ground{};
  std::optional<double> learned_grip{};// [m/s²]
  double reach{};// [m] how far ahead of the vehicle the followed course must go
};

// The course that a vehicle follows beside its designated one: over a stretch ahead of the vehicle, with the way back
// onto the designated path at its end.
struct FollowedCourse
{
  ShiftedPath path;
  Course course;// on path.path()
  ZoneGuard zones;// checked for that course
  PathShift shift;// by the distance along the designated path, not wrapped
};

// Chooses the shift of a vehicle beside its designated path, as a local planner: every `interval`, it looks for the
// cheapest way over the stretch ahead that the local map covers (choose_shift), and takes it when nothing keeps the
// vehicle from driving it (problem_of).
// - The vehicle leaves its path only for ground that is worse there than its map says. Then it stays beside it as long
//   as that is clearly cheaper.
// - It goes only onto ground that it knows well enough.
// - It does not leave its path for lethal ground or a zone on it: the vehicle stops short of that, and the route
//   planner finds a way around.
// - When the vehicle can no longer drive its shift, it goes back to its path if that is clear. If not, it keeps the
//   shift, and the guidance stops short of what is on it.
class ShiftPlanner
{
public:
  void set_params(const ShiftParams& params);
  // A new course: the vehicle is on its path.
  void reset();
  // Makes the next update choose again.
  void refresh() { chosen_at_.reset(); }
  void update(const ShiftSituation& situation);

  // Null while the vehicle follows its designated path.
  [[nodiscard]] auto followed() const -> const FollowedCourse* { return followed_ ? &*followed_ : nullptr; }
  // [m] The progress of the vehicle as `followed` counts it: along the designated path, not wrapped.
  [[nodiscard]] auto unwrapped_progress() const -> double { return progress_; }

private:
  void advance(const ShiftSituation& situation);
  [[nodiscard]] auto next_shift(const ShiftSituation& situation) const -> PathShift;
  void follow(const PathShift& shift, const ShiftSituation& situation);

  ShiftParams params_{};
  PathShift shift_{};
  std::optional<FollowedCourse> followed_;
  double progress_{};// [m]
  std::optional<double> last_progress_;// [m] wrapped
  std::optional<double> chosen_at_;// [s]
};

}// namespace control
