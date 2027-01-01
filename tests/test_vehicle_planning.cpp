#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <utility>
#include <vector>

#include "control/control_runtime.hpp"
#include "planning/control_side.hpp"
#include "planning/planner_map.hpp"
#include "planning/route_planner.hpp"
#include "planning/route_supervisor.hpp"

using Catch::Approx;

// The planner and the route supervisor with the control runtime of a vehicle, as a program on a vehicle joins them.
namespace {
// A controller for a vehicle that is always where its reference is.
struct IdleController
{
  static constexpr auto turn_input = control::TurnInput::steering_angle;

  auto compute(const control::ControlRequest&) -> control::ControllerOutput
  {
    control::ControllerOutput output;
    output.diagnostics.status = control::QpStatus::solved;
    return output;
  }
  void reset() {}
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
};

struct UnknownGround
{
  void update(const control::ControlCycleInput&, const control::ControlInput&) {}
  void set_braking_need(control::BrakingNeed) {}
  void reset() {}
  void forget_last_cycle() {}
  [[nodiscard]] auto estimate() const -> control::GroundEstimate { return {}; }
};

using VehicleRuntime = control::ControlRuntime<IdleController, UnknownGround>;
static_assert(planning::ControlSide<VehicleRuntime>);

auto speed_profile() -> control::SpeedProfileParams
{
  return { .cruise_speed = 5.0,
    .turning_radius = 4.0,
    .min_turning_radius = 3.0,
    .ground = control::GroundCapability{ .terrain = control::Terrain{} } };
}

// A keep-out zone 10 m wide across the straight way along the x axis, on level ground that is known for certain.
auto site_with_pond() -> planning::PlannerWorld
{
  planning::PlannerWorld world{ .ground = {},
    .vehicle = speed_profile(),
    .footprint = { .outline = { { -1.0, -1.0 }, { 3.0, -1.0 }, { 3.0, 1.0 }, { -1.0, 1.0 } } },
    .zones = { { .name = "pond",
      .kind = costmap::ZoneKind::keep_out,
      .boundary = { { 35.0, -5.0 }, { 45.0, -5.0 }, { 45.0, 5.0 }, { 35.0, 5.0 } } } } };
  world.ground["terrain"] = control::terrain_source(control::Terrain{}, 1.0);
  world.ground["surface"] = control::surface_source(control::SurfaceField{}, 1.0);
  return world;
}

class Vehicle
{
public:
  Vehicle()
  {
    runtime_.guidance().set_speed_profile(speed_profile());
    runtime_.guidance().set_gear(control::Gear::drive);
    cycle();
  }

  void cycle()
  {
    const auto& points = runtime_.reference().points;
    if (points.size() > 1) {
      state_ = { .x = points[1].x, .y = points[1].y, .yaw = points[1].yaw, .speed = points[1].speed };
    }
    (void)runtime_.cycle({ .time = time_, .elapsed = 0.1, .estimate = control::exact_estimate(state_, time_) });
    time_ += 0.1;
  }

  [[nodiscard]] auto runtime() -> VehicleRuntime& { return runtime_; }
  [[nodiscard]] auto state() const -> const control::VehicleState& { return state_; }

private:
  VehicleRuntime runtime_{ control::GuidanceParams{}, IdleController{} };
  control::VehicleState state_{};
  double time_{ 0.0 };
};

const planning::RouteRequest straight_ahead{ .waypoints = { { 0.0, 0.0 }, { 80.0, 0.0 } } };
}// namespace

TEST_CASE("A vehicle without a simulator drives an approved route around a zone, and arrives", "[planning][vehicle]")
{
  Vehicle vehicle;
  planning::RoutePlanner planner;
  planner.set_map(planning::PlannerMap::build(site_with_pond()));
  planning::RouteSupervisor supervisor{ false };

  auto result = planner.plan(supervisor.request(vehicle.runtime(), straight_ahead));
  REQUIRE(supervisor.take(vehicle.runtime(), std::move(result)) == planning::Taken::waiting);
  CHECK_FALSE(supervisor.gate().pending()->shaped_legs.empty());
  REQUIRE(supervisor.approve(vehicle.runtime()));

  bool in_pond = false;
  for (int i = 0; i < 600; ++i) {
    vehicle.cycle();
    (void)supervisor.advance(vehicle.runtime());
    const auto& at = vehicle.state();
    in_pond = in_pond or (at.x > 35.0 and at.x < 45.0 and std::abs(at.y) < 5.0);
  }
  CHECK_FALSE(in_pond);
  CHECK(vehicle.state().x == Approx(80.0).margin(1.0));
}

TEST_CASE("The planner builds its map from any source of the ground", "[planning][planner_map]")
{
  auto world = site_with_pond();
  world.zones.clear();
  // A wall along y at x = 20, as a tile of elevation data can give it.
  world.ground["terrain"] = [](double x, double) -> costmap::GroundSample {
    const double slope = x > 19.0 and x < 21.0 ? 5.0 : 0.0;
    return { .grade_east = costmap::Estimate{ .value = slope, .confidence = 1.0 },
      .grade_north = costmap::Estimate{ .value = 0.0, .confidence = 1.0 } };
  };

  const auto map = planning::PlannerMap::build(world);

  REQUIRE(map.has_value());
  const std::vector<control::Waypoint> across{ { 0.0, 0.0 }, { 40.0, 0.0 } };
  const auto verdict = map->judge(control::Path::through_waypoints(across, control::PathClosure::open));
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::lethal_ground);
  CHECK(verdict.impasse->distance < 20.0);
}

TEST_CASE("Without a source of the ground and without zones, the planner has no map", "[planning][planner_map]")
{
  auto world = site_with_pond();
  world.ground.clear();
  world.zones.clear();

  CHECK_FALSE(planning::PlannerMap::build(world).has_value());
}
