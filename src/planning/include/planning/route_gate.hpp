#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "planning/planner_map.hpp"
#include "planning/route_shaping.hpp"
#include "control/reference.hpp"
#include "control/speed_profile.hpp"

namespace planning {

// How a route joins the course of the vehicle: it takes the place of the course, or it comes after its end.
enum class RouteMode { replace, append };

// A route that the operator sends.
struct RouteRequest
{
  std::vector<control::Waypoint> waypoints;
  control::PathClosure closure{ control::PathClosure::open };
  RouteMode mode{ RouteMode::replace };
  std::optional<double> most_offset{};// [m] see control::Course::set_most_offset
};

// What the operator sees before approving a route: the course that the vehicle will drive and the planner's verdict
// on it from where the vehicle stands.
struct RoutePreview
{
  RouteRequest request;
  control::Course course;// with the speeds on the ground of the planner's map
  bool ground_known{ false };// the planner has a map of the ground, so it judges climbs, descents and side slopes
  std::optional<control::Impasse> impasse;// the first place where the vehicle stops on the course or meets lethal ground
  std::optional<costmap::PathCost> cost;// on the planner's traversability map, when the planner has one
  double length{};// [m] of the path
  std::optional<double> time;// [s] to drive the course from rest; empty when the vehicle stops before the end
  std::vector<ShapedLeg> shaped_legs;// the legs that route search changed
  std::size_t appended_from{};// of an append: the index of the first course waypoint that the append adds
  bool leaves_zone{ false };// the planner's way out of the zone that the vehicle is in
  // The course with the speeds of the vehicle's own speed profile, ready for the guidance. Empty: `course` has them.
  std::optional<control::Course> driven{};

  [[nodiscard]] auto traversable() const -> bool { return not impasse; }
  // Moves out the course that the vehicle drives.
  auto take_driven_course() -> control::Course { return driven ? std::move(*driven) : std::move(course); }
};

// The preview of `request`, which the vehicle drives as `course`. The planner judges the course from its start (the
// vehicle) on its map, within the ground that the vehicle learned. It checks turns without a map. With `map`, the
// verdict of the traversability map on the course, the preview gives the route cost, and its impasse is the first of
// the impasse on the course and the lethal ground.
auto preview_route(RouteRequest request,
  control::Course course,
  const control::LearnedGround& learned,
  const std::optional<MapVerdict>& map = std::nullopt) -> RoutePreview;

// The waypoints of a course that takes the place of the vehicle's course. An open route starts at the vehicle, so
// the vehicle does not miss its first waypoint at once. A route whose first waypoint is at the vehicle starts there.
auto replacement_waypoints(std::vector<control::Waypoint> waypoints,
  control::PathClosure closure,
  const control::VehicleState& vehicle) -> std::vector<control::Waypoint>;

// The time to drive `course` from rest: the speed rises at the available acceleration and stays within the speed
// profile. Empty when the vehicle stops before the end. On a closed course: one lap.
auto drive_time(const control::Course& course) -> std::optional<double>;

// Holds a route until the operator approves it. Guidance receives only approved routes.
// - With approval required, a route waits as the pending route. A newer route takes its place.
// - With auto-approve, each route is released at once.
class RouteGate
{
public:
  explicit RouteGate(bool auto_approve) : auto_approve_{ auto_approve } {}

  // The route to send to guidance now, if any, with its preview.
  auto submit(RoutePreview preview) -> std::optional<RoutePreview>;
  // Releases the pending route, with its preview.
  auto approve() -> std::optional<RoutePreview>;
  // Drops the pending route and gives it back for editing.
  auto reject() -> std::optional<RouteRequest>;
  void set_auto_approve(bool auto_approve) { auto_approve_ = auto_approve; }

  [[nodiscard]] auto auto_approve() const -> bool { return auto_approve_; }
  [[nodiscard]] auto pending() const -> const std::optional<RoutePreview>& { return pending_; }

private:
  bool auto_approve_;
  std::optional<RoutePreview> pending_;
};

}// namespace planning
