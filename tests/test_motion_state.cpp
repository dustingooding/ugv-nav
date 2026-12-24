#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstddef>
#include <optional>
#include <variant>
#include <vector>

#include "control/motion_state.hpp"

using control::Driving;
using control::Holding;
using control::MotionInput;
using control::MotionState;
using control::StopCause;
using control::Stopping;
using control::StopKind;
using control::StopRequest;
using control::StopWay;

namespace {
// Each cause as the guidance requests it, from the first in rank to the last.
constexpr std::array ranked{
  StopRequest{ .cause = StopCause::emergency, .kind = StopKind::urgent },
  StopRequest{ .cause = StopCause::zone_breach, .kind = StopKind::urgent },
  StopRequest{ .cause = StopCause::near_block, .kind = StopKind::urgent },
  StopRequest{ .cause = StopCause::park },
  StopRequest{ .cause = StopCause::position_lost },
  StopRequest{ .cause = StopCause::planned_stop, .place = 40.0 },
  StopRequest{ .cause = StopCause::arrival },
  StopRequest{ .cause = StopCause::no_command },
};

constexpr MotionInput moving{ .yaw = 0.5, .at_rest = false, .position = 10.0, .place_tolerance = 1.0 };
constexpr MotionInput at_rest{ .yaw = 0.5, .at_rest = true, .position = 10.0, .place_tolerance = 1.0 };

auto stop_for(StopCause cause) -> StopRequest { return ranked.at(static_cast<std::size_t>(cause)); }
}// namespace

TEST_CASE("Without a stop request there is no stop", "[motion_state]")
{
  CHECK_FALSE(control::resolve_stops({}).has_value());
}

TEST_CASE("Of each pair of stop requests, the first in rank gives the cause and the braking", "[motion_state]")
{
  for (std::size_t first = 0; first < ranked.size(); ++first) {
    for (std::size_t second = first; second < ranked.size(); ++second) {
      CAPTURE(first, second);
      const std::vector in_rank{ ranked[first], ranked[second] };
      const std::vector out_of_rank{ ranked[second], ranked[first] };
      for (const auto& pair : { in_rank, out_of_rank }) {
        const auto stop = control::resolve_stops(pair);
        REQUIRE(stop.has_value());
        CHECK(stop->cause == ranked[first].cause);
        CHECK(stop->kind == ranked[first].kind);
      }
    }
  }
}

TEST_CASE("An urgent stop wins over a comfortable stop of a cause that is before it in rank", "[motion_state]")
{
  const std::vector requests{ StopRequest{ .cause = StopCause::zone_breach, .kind = StopKind::comfortable },
    StopRequest{ .cause = StopCause::park, .kind = StopKind::urgent } };

  CHECK(control::resolve_stops(requests)->cause == StopCause::park);
}

TEST_CASE("A comfortable stop keeps the nearest place that a request on its way has", "[motion_state]")
{
  const std::vector requests{ StopRequest{ .cause = StopCause::park },
    StopRequest{ .cause = StopCause::planned_stop, .place = 40.0 },
    StopRequest{ .cause = StopCause::planned_stop, .place = 30.0 },
    StopRequest{ .cause = StopCause::planned_stop, .way = StopWay::own_heading, .place = 5.0 } };

  CHECK(control::resolve_stops(requests) == StopRequest{ .cause = StopCause::park, .place = 30.0 });
}

TEST_CASE("An urgent stop has no place", "[motion_state]")
{
  const std::vector requests{ stop_for(StopCause::near_block), stop_for(StopCause::planned_stop) };

  CHECK_FALSE(control::resolve_stops(requests)->place.has_value());
}

TEST_CASE("Without a stop, the vehicle drives from every motion state", "[motion_state]")
{
  for (const MotionState& now : { MotionState{ Driving{} },
         MotionState{ Stopping{ stop_for(StopCause::park) } },
         MotionState{ Holding{ .cause = StopCause::park, .yaw = 0.1 } } }) {
    CHECK(control::next_motion(now, std::nullopt, at_rest) == MotionState{ Driving{} });
  }
}

TEST_CASE("A moving vehicle that must stop is stopping, and holds at its heading once it is at rest", "[motion_state]")
{
  for (const auto cause : { StopCause::emergency, StopCause::zone_breach, StopCause::near_block, StopCause::park }) {
    CAPTURE(cause);
    const auto stopping = control::next_motion(Driving{}, stop_for(cause), moving);
    CHECK(stopping == MotionState{ Stopping{ stop_for(cause) } });
    CHECK(control::next_motion(stopping, stop_for(cause), at_rest)
          == MotionState{ Holding{ .cause = cause, .yaw = 0.5 } });
  }
}

TEST_CASE("The hold of an emergency stop, a zone breach and Park goes on when the vehicle slides", "[motion_state]")
{
  for (const auto cause : { StopCause::emergency, StopCause::zone_breach, StopCause::park }) {
    CAPTURE(cause);
    const Holding hold{ .cause = cause, .yaw = 0.1 };
    CHECK(control::next_motion(hold, stop_for(cause), moving) == MotionState{ hold });
  }
}

TEST_CASE("A hold that goes on for another cause keeps its heading", "[motion_state]")
{
  const Holding parked{ .cause = StopCause::park, .yaw = 0.1 };

  CHECK(control::next_motion(parked, stop_for(StopCause::emergency), at_rest)
        == MotionState{ Holding{ .cause = StopCause::emergency, .yaw = 0.1 } });
}

TEST_CASE("A vehicle at rest before the place of a planned stop is not held", "[motion_state]")
{
  const auto stop = stop_for(StopCause::planned_stop);

  CHECK(control::next_motion(Driving{}, stop, at_rest) == MotionState{ Stopping{ stop } });
}

TEST_CASE("A planned stop holds the vehicle at rest at its place, and lets it go when it slides", "[motion_state]")
{
  const auto stop = stop_for(StopCause::planned_stop);
  auto at_place = at_rest;
  at_place.position = 39.5;

  const auto held = control::next_motion(Stopping{ stop }, stop, at_place);
  CHECK(held == MotionState{ Holding{ .cause = StopCause::planned_stop, .yaw = 0.5 } });

  at_place.at_rest = false;
  CHECK(control::next_motion(held, stop, at_place) == MotionState{ Stopping{ stop } });
}

TEST_CASE("At the end of its route and without a command, the vehicle holds at once", "[motion_state]")
{
  for (const auto cause : { StopCause::arrival, StopCause::no_command }) {
    CHECK(control::next_motion(Driving{}, stop_for(cause), moving)
          == MotionState{ Holding{ .cause = cause, .yaw = 0.5 } });
  }
}
