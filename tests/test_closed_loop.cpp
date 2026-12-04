#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include "control/angles.hpp"
#include "control/closed_loop_simulation.hpp"
#include "control/default_tuning.hpp"
#include "control/local_grade.hpp"
#include "control/surface.hpp"

using Catch::Approx;

namespace {
using AckermannController = control::MpcController<control::TerrainAwareModel<control::AckermannModel>>;
using SkidSteerController = control::MpcController<control::TerrainAwareModel<control::SkidSteerModel>>;
using AckermannSimulation = control::ClosedLoopSimulation<control::AckermannPlant, AckermannController>;
using SkidSteerSimulation = control::ClosedLoopSimulation<control::SkidSteerPlant, SkidSteerController>;

constexpr double two_degrees = 2.0 * std::numbers::pi / 180.0;

const std::vector<control::Waypoint> s_curve{ { 0, 0 }, { 25, 0 }, { 45, 15 }, { 65, 15 }, { 85, 0 }, { 110, 0 } };
const std::vector<control::Waypoint>
  hairpins{ { 0, 0 }, { 30, 0 }, { 38, 6 }, { 30, 12 }, { 0, 12 }, { -8, 18 }, { 0, 24 }, { 30, 24 } };

auto make_ackermann_simulation(control::AckermannPlantParams plant = control::AckermannDefaults::plant())
  -> AckermannSimulation
{
  using Defaults = control::AckermannDefaults;
  control::SimulationConfig config;
  config.speed_profile = Defaults::speed_profile();
  return AckermannSimulation{ config,
    control::AckermannPlant{ plant, {} },
    AckermannController{
      { .kinematics = Defaults::model(), .terrain = {}, .body = Defaults::plant().body }, Defaults::mpc() } };
}

auto make_skid_steer_simulation(control::SkidSteerPlantParams plant = control::SkidSteerDefaults::plant())
  -> SkidSteerSimulation
{
  using Defaults = control::SkidSteerDefaults;
  control::SimulationConfig config;
  config.speed_profile = Defaults::speed_profile();
  return SkidSteerSimulation{ config,
    control::SkidSteerPlant{ plant, {} },
    SkidSteerController{
      { .kinematics = Defaults::model(), .terrain = {}, .body = Defaults::plant().body }, Defaults::mpc() } };
}

// Places the terrain under the plant. The controller stays honest: it only ever
// learns the *current* local grade, through the local-grade hook (an IMU
// surrogate), never the terrain map. The planner keeps the map.
template<typename Simulation>
void set_terrain(Simulation& simulation,
  const control::Terrain& terrain,
  bool terrain_aware = true,
  bool follow_grade_trend = true)
{
  using Controller = std::decay_t<decltype(simulation.controller())>;
  using Plant = std::decay_t<decltype(simulation.plant())>;
  simulation.plant().set_terrain(terrain);
  simulation.set_control_hook(control::local_grade_hook<Controller, Plant>(terrain_aware, follow_grade_trend));
  auto config = simulation.config();
  if (terrain_aware) {
    config.speed_profile.ground = control::GroundCapability{
      .terrain = terrain, .body = simulation.plant().params().body, .limits = simulation.plant().params().longitudinal
    };
  }
  simulation.set_config(config);
}

// Places a surface friction field under the plant (the controller remains
// unaware of it).
template<typename Simulation> void set_surface(Simulation& simulation, const control::SurfaceField& surface)
{
  simulation.plant().set_surface(surface);
}

// A 4 m ridge across the x axis at x = 60 (peak grade about 16%).
const control::Terrain ridge{ .hills = { { .x = 60.0, .y = 0.0, .height = 4.0, .radius = 15.0 } } };
const control::Terrain rolling_hills{ .grade_east = 0.02,
  .hills = { { .x = 30.0, .y = 10.0, .height = 3.0, .radius = 10.0 },
    { .x = 70.0, .y = 5.0, .height = -2.0, .radius = 12.0 },
    { .x = 95.0, .y = 20.0, .height = 2.5, .radius = 9.0 } } };

template<typename Simulation> void run_for(Simulation& simulation, double seconds, auto&& on_step)
{
  const double end = simulation.time() + seconds;
  while (simulation.time() < end) {
    simulation.step();
    on_step(simulation);
  }
}

template<typename Simulation> void run_for(Simulation& simulation, double seconds)
{
  run_for(simulation, seconds, [](const Simulation&) {});
}

// Largest speed error while driving east at 8 m/s across the given terrain,
// ignoring the first `settle` seconds.
auto max_speed_error_crossing(const control::Terrain& terrain,
  bool terrain_aware,
  double settle = 0.5,
  bool follow_grade_trend = true) -> double
{
  auto simulation = make_ackermann_simulation();
  set_terrain(simulation, terrain, terrain_aware, follow_grade_trend);
  simulation.reset({ .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 8.0 });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 8.0 });

  double max_error = 0.0;
  run_for(simulation, 16.0, [&](const AckermannSimulation& sim) {
    if (sim.time() > settle) { max_error = std::max(max_error, std::abs(sim.plant().state().speed - 8.0)); }
  });
  return max_error;
}

template<typename Simulation> void require_all_waypoints_achieved(const Simulation& simulation, std::size_t count)
{
  const auto& mission = *simulation.mission();
  REQUIRE(mission.history().size() == count);
  for (const auto& record : mission.history()) { CHECK(record.within_tolerance); }
}

auto heading_error(const control::VehicleState& state, double heading) -> double
{
  return std::abs(control::wrap_angle(state.yaw - heading));
}
}// namespace

TEST_CASE(
  "Ackermann closed loop: accelerates to a commanded speed within the "
  "acceleration limit",
  "[closed_loop]")
{
  auto simulation = make_ackermann_simulation();
  simulation.command_heading_speed({ .heading = 0.0, .speed = 10.0 });

  double peak_acceleration = 0.0;
  run_for(simulation, 10.0, [&](const AckermannSimulation& sim) {
    peak_acceleration = std::max(peak_acceleration, sim.plant().actuators().acceleration);
  });

  CHECK(simulation.plant().state().speed == Approx(10.0).margin(0.2));
  CHECK(peak_acceleration <= Approx(simulation.plant().params().longitudinal.max_acceleration));
}

TEST_CASE(
  "Ackermann closed loop: settles on a commanded heading and speed "
  "within the steering limit",
  "[closed_loop]")
{
  auto simulation = make_ackermann_simulation();
  simulation.command_heading_speed({ .heading = std::numbers::pi / 2.0, .speed = 6.0 });

  double peak_steering = 0.0;
  run_for(simulation, 12.0, [&](const AckermannSimulation& sim) {
    peak_steering = std::max(peak_steering, std::abs(sim.plant().actuators().turn));
  });

  CHECK(heading_error(simulation.plant().state(), std::numbers::pi / 2.0) < two_degrees);
  CHECK(simulation.plant().state().speed == Approx(6.0).margin(0.2));
  CHECK(peak_steering <= Approx(simulation.plant().params().geometry.max_steering_angle));
}

TEST_CASE("Ackermann closed loop: completes a U-turn to reverse direction of travel", "[closed_loop]")
{
  auto simulation = make_ackermann_simulation();
  simulation.reset({ .x = 0.0, .y = 0.0, .yaw = std::numbers::pi / 2.0, .speed = 5.0 });
  simulation.command_heading_speed({ .heading = -std::numbers::pi / 2.0, .speed = 5.0 });

  run_for(simulation, 20.0);

  CHECK(heading_error(simulation.plant().state(), -std::numbers::pi / 2.0) < two_degrees);
}

TEST_CASE(
  "Ackermann closed loop: reaches every waypoint of an open S-curve "
  "and stops at the last",
  "[closed_loop]")
{
  auto simulation = make_ackermann_simulation();
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  double max_lateral_error = 0.0;
  run_for(simulation, 60.0, [&](const AckermannSimulation& sim) {
    max_lateral_error = std::max(max_lateral_error, std::abs(sim.mission()->lateral_error()));
  });

  require_all_waypoints_achieved(simulation, s_curve.size());
  CHECK(simulation.mission()->completed());
  CHECK(simulation.plant().state().speed < 0.2);
  CHECK(max_lateral_error < 0.5);
}

TEST_CASE("Ackermann closed loop: slows but keeps moving to rejoin a path it is well beside", "[closed_loop]")
{
  // Well past the recovery governor's distance: the reference speed is cut to a floor fraction of the planned speed,
  // which must still keep the vehicle moving rather than bring it to a stop.
  auto simulation = make_ackermann_simulation();
  simulation.reset({ .x = 0.0, .y = -6.0, .yaw = 0.0, .speed = 5.0 });
  simulation.follow_waypoints({ { 0, 0 }, { 100, 0 }, { 200, 0 } }, control::PathClosure::open);

  run_for(simulation, 30.0);

  CHECK(std::abs(simulation.mission()->lateral_error()) < 0.5);
  CHECK(simulation.plant().state().x > 30.0);
}

TEST_CASE("Ackermann closed loop: recovers from a stop wide of a hairpin apex", "[closed_loop]")
{
  // Slid 6.7 m wide of the apex at (94, 20), facing back across the path, at rest.
  const std::vector<control::Waypoint> loop{
    { 5, 13 }, { 78, 13 }, { 91, 16 }, { 94, 20 }, { 91, 24 }, { 78, 27 }, { 5, 27 }, { -8, 24 }, { -11, 20 }, { -8, 16 }
  };
  auto simulation = make_ackermann_simulation();
  simulation.reset({ .x = 100.6, .y = 18.9, .yaw = 1.727, .speed = 0.0 });
  simulation.follow_waypoints(loop, control::PathClosure::closed);

  run_for(simulation, 15.0);

  CHECK(std::abs(simulation.mission()->lateral_error()) < 0.5);
  CHECK(simulation.plant().state().x < 70.0);
}

TEST_CASE("Ackermann closed loop: recovers from a stop wide of a hairpin apex, facing away from the path",
  "[closed_loop]")
{
  // At rest 6.7 m wide of the apex at (94, 20), facing away from it: heading for the nearest point of the path only
  // drives the vehicle further off it, so it must turn around and rejoin further along.
  const std::vector<control::Waypoint> loop{
    { 5, 13 }, { 78, 13 }, { 91, 16 }, { 94, 20 }, { 91, 24 }, { 78, 27 }, { 5, 27 }, { -8, 24 }, { -11, 20 }, { -8, 16 }
  };
  for (const double yaw : { 0.6, -1.0 }) {
    auto simulation = make_ackermann_simulation();
    simulation.reset({ .x = 100.6, .y = 18.9, .yaw = yaw, .speed = 0.0 });
    simulation.follow_waypoints(loop, control::PathClosure::closed);

    run_for(simulation, 30.0);

    CHECK(std::abs(simulation.mission()->lateral_error()) < 0.5);
    CHECK(simulation.plant().state().x < 70.0);
  }
}

TEST_CASE(
  "Ackermann closed loop: laps a closed course repeatedly hitting "
  "every waypoint",
  "[closed_loop]")
{
  auto simulation = make_ackermann_simulation();
  simulation.follow_waypoints({ { 0, 0 }, { 40, 0 }, { 55, 20 }, { 40, 40 }, { 0, 40 }, { -15, 20 } }, control::PathClosure::closed);

  run_for(simulation, 120.0);

  const auto& mission = *simulation.mission();
  CHECK(mission.laps() >= 2);
  for (const auto& record : mission.history()) { CHECK(record.within_tolerance); }
}

TEST_CASE(
  "Ackermann closed loop: achieves waypoints despite model mismatch, "
  "lag and sensor noise",
  "[closed_loop]")
{
  auto plant = control::AckermannDefaults::plant();
  plant.geometry.wheelbase = 3.1;
  plant.steering_time_constant = 0.3;
  auto simulation = make_ackermann_simulation(plant);
  auto config = simulation.config();
  config.noise = { .position = 0.05, .yaw = 0.01, .speed = 0.05 };
  simulation.set_config(config);
  // The controller is told how far off its noisy speed measurement may be (three standard deviations).
  auto controller_config = simulation.controller().config();
  controller_config.speed_sensing_tolerance = 0.15;
  simulation.controller().set_config(controller_config);
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  run_for(simulation, 60.0);

  require_all_waypoints_achieved(simulation, s_curve.size());
}

TEST_CASE(
  "Ackermann closed loop: resetting restarts an active waypoint "
  "mission on the same course",
  "[closed_loop]")
{
  auto simulation = make_ackermann_simulation();
  simulation.follow_waypoints(s_curve, control::PathClosure::open);
  run_for(simulation, 5.0);

  simulation.reset({});

  REQUIRE(simulation.mission().has_value());
  CHECK(simulation.mission()->course().waypoints().size() == s_curve.size());
  CHECK(simulation.mission()->history().size() == 1);
}

TEST_CASE("Skid-steer closed loop: pivots in place to a new heading at zero speed", "[closed_loop][skid_steer]")
{
  auto simulation = make_skid_steer_simulation();
  simulation.command_heading_speed({ .heading = std::numbers::pi / 2.0, .speed = 0.0 });

  run_for(simulation, 6.0);

  const auto& state = simulation.plant().state();
  CHECK(heading_error(state, std::numbers::pi / 2.0) < two_degrees);
  CHECK(std::hypot(state.x, state.y) < 0.3);
}

TEST_CASE("Skid-steer closed loop: keeps accelerating on mud whose rolling resistance it does not model",
  "[closed_loop][skid_steer]")
{
  // Mud quintuples rolling resistance: nearly all of the 3 m/s² drive. The controller predicts dry ground and must
  // learn the extra load from what it measures, or it settles at a crawl where the unmodelled load cancels its plan.
  auto simulation = make_skid_steer_simulation();
  set_surface(simulation, control::SurfaceField{ .grip = 0.45, .drag = 5.0, .patches = {} });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 3.0 });

  run_for(simulation, 40.0);

  CHECK(simulation.plant().state().speed > 1.5);
}

TEST_CASE("Skid-steer closed loop: slows to a lower commanded speed on mud whose rolling resistance it does not model",
  "[closed_loop][skid_steer]")
{
  auto simulation = make_skid_steer_simulation();
  set_surface(simulation, control::SurfaceField{ .grip = 0.45, .drag = 5.0, .patches = {} });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 3.0 });
  run_for(simulation, 40.0);

  simulation.command_heading_speed({ .heading = 0.0, .speed = 1.5 });
  run_for(simulation, 5.0);

  CHECK(simulation.plant().state().speed == Approx(1.5).margin(0.15));

  CHECK(simulation.plant().state().speed == Approx(1.5).margin(0.15));
}

TEST_CASE("Skid-steer closed loop: settles on a commanded heading and speed", "[closed_loop][skid_steer]")
{
  auto simulation = make_skid_steer_simulation();
  simulation.command_heading_speed({ .heading = -2.0, .speed = 3.0 });

  run_for(simulation, 10.0);

  CHECK(heading_error(simulation.plant().state(), -2.0) < two_degrees);
  CHECK(simulation.plant().state().speed == Approx(3.0).margin(0.15));
}

TEST_CASE(
  "Skid-steer closed loop: reaches every waypoint of an open S-curve "
  "and stops at the last",
  "[closed_loop][skid_steer]")
{
  auto simulation = make_skid_steer_simulation();
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  double max_lateral_error = 0.0;
  run_for(simulation, 90.0, [&](const SkidSteerSimulation& sim) {
    max_lateral_error = std::max(max_lateral_error, std::abs(sim.mission()->lateral_error()));
  });

  require_all_waypoints_achieved(simulation, s_curve.size());
  CHECK(simulation.mission()->completed());
  CHECK(max_lateral_error < 0.5);
}

TEST_CASE("Skid-steer closed loop: follows tight hairpins", "[closed_loop][skid_steer]")
{
  auto simulation = make_skid_steer_simulation();
  simulation.follow_waypoints(hairpins, control::PathClosure::open);

  run_for(simulation, 90.0);

  require_all_waypoints_achieved(simulation, hairpins.size());
}

TEST_CASE(
  "Skid-steer closed loop: achieves waypoints despite track slip, lag "
  "and sensor noise",
  "[closed_loop][skid_steer]")
{
  auto plant = control::SkidSteerDefaults::plant();
  plant.geometry.track_width = 1.35;
  plant.turn_efficiency = 0.7;
  plant.track_time_constant = 0.3;
  auto simulation = make_skid_steer_simulation(plant);
  auto config = simulation.config();
  config.noise = { .position = 0.05, .yaw = 0.01, .speed = 0.05 };
  simulation.set_config(config);
  // The controller is told how far off its noisy speed measurement may be (three standard deviations).
  auto controller_config = simulation.controller().config();
  controller_config.speed_sensing_tolerance = 0.15;
  simulation.controller().set_config(controller_config);
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  run_for(simulation, 90.0);

  require_all_waypoints_achieved(simulation, s_curve.size());
}

TEST_CASE(
  "Ackermann closed loop: holds speed up a constant incline, from the current grade or by learning it as a load",
  "[closed_loop][terrain]")
{
  // On a constant grade the honest "current grade, held over the horizon" estimate is exact, so feeding it forward
  // (from a local IMU reading, no map) holds speed. Without it the grade is an unmodelled load, which the controller
  // learns from its own speed measurements (offset-free tracking), so speed holds too rather than sagging.
  const double with_grade = max_speed_error_crossing({ .grade_east = 0.1 }, true, 8.0);
  const double without_grade = max_speed_error_crossing({ .grade_east = 0.1 }, false, 8.0);

  CHECK(with_grade < 0.1);
  CHECK(without_grade < 0.1);
}

TEST_CASE(
  "Ackermann closed loop: local grade prediction tracks speed better "
  "than a flat-ground model",
  "[closed_loop][terrain]")
{
  // Over a sharp ridge the grade reverses at the crest, which the current-grade
  // estimate cannot anticipate, so the honest controller does worse than a
  // map-aware one would — but still markedly better than ignoring grade
  // entirely.
  const double aware = max_speed_error_crossing(ridge, true);
  const double unaware = max_speed_error_crossing(ridge, false);

  CHECK(aware < unaware);
  CHECK(unaware - aware > 0.4);
}

TEST_CASE("Ackermann closed loop: following the grade's trend from its pitch rate, it holds speed over a ridge better",
  "[closed_loop][terrain]")
{
  // Over the crest the grade falls away: held, the climb's grade has the controller keep driving into the descent;
  // followed as the IMU's pitch rate shows it changing, the controller eases off as the ground does.
  const double following = max_speed_error_crossing(ridge, true, 0.5, true);
  const double holding = max_speed_error_crossing(ridge, true, 0.5, false);

  CHECK(following < 0.7 * holding);
}

TEST_CASE(
  "Ackermann closed loop: reaches every waypoint of an S-curve over "
  "rolling hills",
  "[closed_loop][terrain]")
{
  auto simulation = make_ackermann_simulation();
  set_terrain(simulation, rolling_hills);
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  run_for(simulation, 60.0);

  require_all_waypoints_achieved(simulation, s_curve.size());
  CHECK(simulation.mission()->completed());
}

TEST_CASE(
  "Skid-steer closed loop: reaches every waypoint of an S-curve over "
  "rolling hills",
  "[closed_loop][skid_steer][terrain]")
{
  auto simulation = make_skid_steer_simulation();
  set_terrain(simulation, rolling_hills);
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  run_for(simulation, 90.0);

  require_all_waypoints_achieved(simulation, s_curve.size());
  CHECK(simulation.mission()->completed());
}

TEST_CASE(
  "Skid-steer closed loop: stops at the foot of an impassable slope "
  "with the solver still healthy",
  "[closed_loop][skid_steer][terrain]")
{
  auto simulation = make_skid_steer_simulation();
  set_terrain(simulation, { .hills = { { .x = 20.0, .y = 0.0, .height = 15.0, .radius = 8.0 } } });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 3.0 });

  bool solver_always_usable = true;
  run_for(simulation, 20.0, [&](const SkidSteerSimulation& sim) {
    solver_always_usable = solver_always_usable and control::is_usable(sim.last_output().diagnostics.status);
  });

  CHECK(simulation.plant().state().x < 20.0);
  CHECK(simulation.plant().state().speed < 0.1);
  CHECK(solver_always_usable);
}

TEST_CASE("Ackermann closed loop: learns the grip of unexpected ice from its wheels spinning at launch",
  "[closed_loop][grip]")
{
  // Straight ahead there is no cornering to fall short: only the wheel-speed sensors show that the tyres are at the grip.
  auto simulation = make_ackermann_simulation();
  set_surface(simulation, control::SurfaceField{ .grip = 0.12, .drag = 1.0, .patches = {} });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 8.0 });

  run_for(simulation, 3.0);

  const double ice_grip = control::AckermannDefaults::plant().body.traction_coefficient * 0.12 * control::standard_gravity;
  CHECK(simulation.controller().grip() < 1.3 * ice_grip);
}

TEST_CASE("Ackermann closed loop: with its drive sensed, learns the grip of slick ground from its wheels' slip before "
          "they spin",
  "[closed_loop][grip]")
{
  // Slick enough that the cautious launch uses most of the grip, but not all: the tyres bend over their curve without
  // spinning, and the slip shows how near the grip they are.
  auto simulation = make_ackermann_simulation();
  set_surface(simulation, control::SurfaceField{ .grip = 0.2, .drag = 1.0, .patches = {} });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 8.0 });

  bool spun = false;
  for (int step = 0; step < 500; ++step) {
    simulation.step();
    const double speed = simulation.plant().state().speed;
    spun = spun or simulation.plant().wheel_speed() - speed > 0.2 + 0.05 * speed;
  }

  const double slick_grip = control::AckermannDefaults::plant().body.traction_coefficient * 0.2 * control::standard_gravity;
  CHECK_FALSE(spun);
  CHECK(simulation.controller().grip() == Approx(slick_grip).epsilon(0.02));
}

TEST_CASE("Skid-steer closed loop: learns the grip of unexpected ice from its tracks spinning at launch",
  "[closed_loop][grip][skid_steer]")
{
  auto simulation = make_skid_steer_simulation();
  set_surface(simulation, control::SurfaceField{ .grip = 0.12, .drag = 1.0, .patches = {} });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 3.0 });

  run_for(simulation, 3.0);

  const double ice_grip = control::SkidSteerDefaults::plant().body.traction_coefficient * 0.12 * control::standard_gravity;
  CHECK(simulation.controller().grip() < 1.3 * ice_grip);
}
