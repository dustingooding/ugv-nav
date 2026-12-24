#pragma once

#include <optional>
#include <span>
#include <variant>

#include "control/reference.hpp"

namespace control {

// Why the vehicle must stop, from the first in rank to the last. Of the requests that brake equally hard, the first in
// rank gives the cause that the guidance reports.
enum class StopCause {
  emergency,// the emergency stop is latched
  zone_breach,// the vehicle is in a zone that its command does not drive it out of
  near_block,// a zone or lethal ground is nearer than the planned braking
  park,// the gear is Park
  position_lost,// the vehicle does not know well enough where it is
  planned_stop,// the plan stops short of a block, or where the vehicle waits for a new route
  arrival,// the vehicle arrived at the end of its open route
  no_command// there is no command to follow
};

// Where the vehicle goes while it stops.
enum class StopWay { course, own_heading, commanded_heading };

struct StopRequest
{
  StopCause cause{};
  StopKind kind{ StopKind::comfortable };
  StopWay way{ StopWay::course };
  // [m] Where the vehicle must be at rest: along the course, or ahead on a heading. Empty: it stops at once.
  std::optional<double> place{};

  auto operator==(const StopRequest&) const -> bool = default;
};

// The one stop that satisfies `requests`, or empty without a request.
// - The hardest braking wins. Of equal kinds, the first cause in rank wins.
// - A comfortable stop keeps the nearest place that a comfortable request on the same way has. An urgent stop has no
//   place: it brakes as hard as it can.
auto resolve_stops(std::span<const StopRequest> requests) -> std::optional<StopRequest>;

// The vehicle follows its command.
struct Driving
{
  auto operator==(const Driving&) const -> bool = default;
};

// The vehicle moves toward a stop.
struct Stopping
{
  StopRequest stop;

  auto operator==(const Stopping&) const -> bool = default;
};

// The brakes hold the vehicle.
struct Holding
{
  StopCause cause{};
  double yaw{};// [rad] the heading at which the hold started

  auto operator==(const Holding&) const -> bool = default;
};

using MotionState = std::variant<Driving, Stopping, Holding>;

// What the next motion state depends on, from the measurements of the cycle.
struct MotionInput
{
  double yaw{};// [rad]
  bool at_rest{};
  double position{};// [m] of the vehicle, as StopRequest::place counts it
  double place_tolerance{};// [m] a vehicle at rest within this distance of the place is at its stop
};

// The motion state after `now`, for the resolved stop of this cycle.
// - Without a stop, the vehicle drives.
// - At the end of its route and without a command, it holds.
// - A planned stop holds the vehicle only while it is at rest at the place.
// - Any other stop holds the vehicle once it is at rest. The hold of an emergency stop, a zone breach, Park and a lost
//   position goes on when the vehicle slides.
// A hold that goes on keeps its heading, also when its cause changes.
auto next_motion(const MotionState& now, const std::optional<StopRequest>& stop, const MotionInput& input)
  -> MotionState;

}// namespace control
