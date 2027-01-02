#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <vector>

#include "planning/supervisor.hpp"
#include "control/angles.hpp"
#include "control/ground_costmap.hpp"
#include "control/guided_drive.hpp"
#include "control/path.hpp"
#include "control/surface.hpp"
#include "sim/autopilot_plant.hpp"
#include "sim/closed_loop_simulation.hpp"
#include "sim/mavlink_guided_link.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;

namespace {
using app::AckermannSimulation;
using app::SkidSteerSimulation;
using MavlinkGuidedSimulation = app::GuidedAckermannSimulation;
using AckermannController = app::AckermannVehicle::Controller;
using SkidSteerController = app::SkidSteerVehicle::Controller;
using AckermannGroundEstimator = app::AckermannVehicle::GroundEstimator;
using SkidSteerGroundEstimator = app::SkidSteerVehicle::GroundEstimator;

constexpr double two_degrees = 2.0 * std::numbers::pi / 180.0;

const std::vector<control::Waypoint> s_curve{ { 0, 0 }, { 25, 0 }, { 45, 15 }, { 65, 15 }, { 85, 0 }, { 110, 0 } };
const std::vector<control::Waypoint>
  hairpins{ { 0, 0 }, { 30, 0 }, { 38, 6 }, { 30, 12 }, { 0, 12 }, { -8, 18 }, { 0, 24 }, { 30, 24 } };

// The controller of the setup, with the body of the setup's plant. `plant` is the true vehicle, which can differ.
auto make_ackermann_simulation(const app::AckermannSetup& setup, sim::AckermannPlantParams plant) -> AckermannSimulation
{
  sim::SimulationConfig config;
  config.speed_profile = setup.speed_profile;
  config.guidance = setup.guidance;
  config.imu_mount = plant.chassis.imu;
  return AckermannSimulation{ config,
    sim::AckermannPlant{ plant, {} },
    AckermannController{ app::prediction_model(setup), setup.mpc },
    AckermannGroundEstimator{
      app::prediction_model(setup), app::ground_estimator_config<app::AckermannVehicle>(setup) } };
}

auto make_ackermann_simulation(const app::AckermannSetup& setup = shipped::f150()) -> AckermannSimulation
{
  return make_ackermann_simulation(setup, setup.plant);
}

auto make_skid_steer_simulation(sim::SkidSteerPlantParams plant = shipped::warthog().plant) -> SkidSteerSimulation
{
  const auto& setup = shipped::warthog();
  sim::SimulationConfig config;
  config.speed_profile = setup.speed_profile;
  config.imu_mount = plant.chassis.imu;
  return SkidSteerSimulation{ config,
    sim::SkidSteerPlant{ plant, {} },
    SkidSteerController{ app::prediction_model(setup), setup.mpc },
    SkidSteerGroundEstimator{
      app::prediction_model(setup), app::ground_estimator_config<app::SkidSteerVehicle>(setup) },
    control::SideSpeedDrive{ setup.drive } };
}

// Puts the terrain under the plant. The controller learns only the current local grade, from the slope of the
// estimate. It gets no terrain map. The planner keeps the map.
template<typename Simulation>
void set_terrain(Simulation& simulation,
  const control::Terrain& terrain,
  bool terrain_aware = true,
  bool follow_grade_trend = true)
{
  simulation.plant().set_terrain(terrain);
  simulation.set_local_ground({ .terrain_aware = terrain_aware, .follow_grade_trend = follow_grade_trend });
  auto config = simulation.config();
  if (terrain_aware) {
    config.speed_profile.ground = control::GroundCapability{
      .terrain = terrain, .body = simulation.plant().params().body, .limits = simulation.plant().params().longitudinal
    };
  }
  simulation.set_config(config);
}

// Puts a surface friction field under the plant. The controller does not know it.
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

// Largest speed error while driving east at 8 m/s across the given terrain, after the first `settle` seconds.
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
  CHECK(peak_steering <= Approx(simulation.plant().params().steering.max_steering_angle));
}

TEST_CASE("Ackermann closed loop: sides S-bends as closely at a 1 kHz control rate as at 100 Hz", "[closed_loop]")
{
  const std::vector<control::Waypoint> bends{ { 0, 10 }, { 25, -5 }, { 50, 12 }, { 75, -5 }, { 100, 10 } };
  const auto largest_lateral_error_at = [&](double control_rate) {
    auto simulation = make_ackermann_simulation();
    auto config = simulation.config();
    config.control_period = 1.0 / control_rate;
    simulation.set_config(config);
    const auto start = control::Path::through_waypoints(bends, control::PathClosure::open).sample(0.0);
    simulation.reset({ .x = start.x, .y = start.y, .yaw = start.yaw, .speed = 0.0 });
    simulation.follow_waypoints(bends, control::PathClosure::open);
    double largest = 0.0;
    run_for(simulation, 10.0, [&](const AckermannSimulation& sim) {
      largest = std::max(largest, std::abs(sim.mission()->lateral_error()));
    });
    return largest;
  };

  const double at_100_hz = largest_lateral_error_at(100.0);
  const double at_1_khz = largest_lateral_error_at(1000.0);

  CHECK(at_1_khz <= 1.5 * at_100_hz);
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

TEST_CASE("X-Maxx closed loop: reaches every waypoint of an open S-curve within its tolerance, inside its limits, and "
          "stops at the last",
  "[closed_loop][x_maxx]")
{
  auto simulation = make_ackermann_simulation(shipped::x_maxx());
  simulation.follow_waypoints(s_curve, control::PathClosure::open);
  const auto& limits = simulation.plant().params();

  double max_lateral_error = 0.0;
  double peak_steering = 0.0;
  double peak_acceleration = 0.0;
  run_for(simulation, 60.0, [&](const AckermannSimulation& sim) {
    max_lateral_error = std::max(max_lateral_error, std::abs(sim.mission()->lateral_error()));
    peak_steering = std::max(peak_steering, std::abs(sim.plant().actuators().turn));
    peak_acceleration = std::max(peak_acceleration, sim.plant().actuators().acceleration);
  });

  require_all_waypoints_achieved(simulation, s_curve.size());
  CHECK(simulation.mission()->completed());
  CHECK(simulation.plant().state().speed < 0.2);
  CHECK(max_lateral_error < 0.25);
  CHECK(peak_steering <= Approx(limits.steering.max_steering_angle));
  CHECK(peak_acceleration <= Approx(limits.longitudinal.max_acceleration));
}

namespace {
// The X-Maxx behind its tuned autopilot, with the setpoint and the telemetry as MAVLink frames.
auto make_mavlink_guided_simulation(sim::TelemetryRates rates = {}, control::ClockModel autopilot_clock = {})
  -> MavlinkGuidedSimulation
{
  const auto& setup = shipped::x_maxx();
  const auto plant = setup.plant;
  sim::SimulationConfig config;
  config.speed_profile = setup.speed_profile;
  config.guidance = setup.guidance;
  config.imu_mount = plant.chassis.imu;
  const auto ground_estimator = app::ground_estimator_config<app::GuidedAckermannVehicle>(setup);
  const auto autopilot = sim::tuned_autopilot(plant, setup.speed_profile.cruise_speed);
  const control::GuidedDriveParams leads{ .speed_lead =
                                            1.0 / (autopilot.speed.p * plant.longitudinal.max_acceleration),
    .yaw_rate_lead = plant.steering_time_constant };
  return MavlinkGuidedSimulation{ config,
    sim::AutopilotPlant{ sim::AckermannPlant{ plant, {} }, autopilot },
    AckermannController{ app::prediction_model(setup), setup.mpc },
    AckermannGroundEstimator{ app::prediction_model(setup), ground_estimator },
    control::GuidedDrive{ leads },
    sim::MavlinkGuidedLink{ { .rates = rates,
      .imu_mount = plant.chassis.imu,
      .max_acceleration = plant.longitudinal.max_acceleration,
      .max_deceleration = plant.longitudinal.max_deceleration,
      .autopilot_clock = autopilot_clock } } };
}
}// namespace

TEST_CASE("X-Maxx closed loop: when the controller hangs, the command gate stops the truck and it waits for Drive",
  "[closed_loop][x_maxx][mavlink][command_gate]")
{
  auto simulation = make_mavlink_guided_simulation();
  const auto& profile = shipped::x_maxx().speed_profile;
  const control::CommandGateLimits limits{ .most_speed = profile.cruise_speed,
    .stop_deceleration = profile.max_deceleration };
  simulation.set_command_gate(limits);
  simulation.follow_waypoints({ { 0.0, 0.0 }, { 60.0, 0.0 } }, control::PathClosure::open);
  const auto speed = [&] { return simulation.plant().state().speed; };
  const auto drive_for = [&](double duration) { run_for(simulation, duration, [](const auto&) {}); };
  drive_for(8.0);
  REQUIRE(speed() > 3.5);

  simulation.silence_controller(true);
  const double hung_at = simulation.plant().state().x;
  drive_for(4.0);

  // 1.2 m in the command timeout, 3.2 m on the ramp, and the lag of the speed loop.
  CHECK(speed() < 0.05);
  CHECK(simulation.plant().state().x - hung_at < 7.0);
  CHECK(simulation.command_gate()->is_stopping());
  CHECK(simulation.guidance().status().gear == control::Gear::park);

  simulation.silence_controller(false);
  drive_for(2.0);
  CHECK(speed() < 0.05);

  simulation.set_gear(control::Gear::drive);
  drive_for(4.0);
  CHECK(speed() > 2.0);
  CHECK_FALSE(simulation.command_gate()->is_stopping());
}

TEST_CASE("X-Maxx closed loop: when the controller hangs in reverse, the command gate stops the truck and holds it",
  "[closed_loop][x_maxx][mavlink][command_gate][reverse]")
{
  auto simulation = make_mavlink_guided_simulation();
  simulation.set_command_gate(app::command_gate_limits(shipped::x_maxx(), simulation.config().control_period));
  simulation.set_travel_direction(control::TravelDirection::reverse);
  simulation.follow_waypoints({ { 0.0, 0.0 }, { -30.0, 0.0 } }, control::PathClosure::open);
  const auto speed = [&] { return simulation.plant().state().speed; };
  const auto drive_for = [&](double duration) { run_for(simulation, duration, [](const auto&) {}); };
  drive_for(6.0);
  REQUIRE(speed() < -1.2);
  CHECK_FALSE(simulation.command_gate()->is_stopping());

  simulation.silence_controller(true);
  drive_for(3.0);

  CHECK(std::abs(speed()) < 0.05);
  CHECK(simulation.command_gate()->is_stopping());
  CHECK(simulation.guidance().status().gear == control::Gear::park);
}

TEST_CASE("MAVLink link: in reverse, a negative throttle drives the vehicle and a positive one brakes it",
  "[mavlink][reverse]")
{
  using control::TravelDirection;
  const sim::MavlinkGuidedLink link{ { .max_acceleration = 2.0, .max_deceleration = 5.0 } };

  CHECK(link.drive(0.5, TravelDirection::forward) == 1.0);
  CHECK(link.drive(-0.5, TravelDirection::forward) == -2.5);
  CHECK(link.drive(-0.5, TravelDirection::reverse) == -1.0);
  CHECK(link.drive(0.5, TravelDirection::reverse) == 2.5);
}

TEST_CASE("X-Maxx closed loop: Drive does not take the truck out of the stop of the command gate before it is at rest",
  "[closed_loop][x_maxx][mavlink][command_gate]")
{
  auto simulation = make_mavlink_guided_simulation();
  simulation.set_command_gate({});
  simulation.follow_waypoints({ { 0.0, 0.0 }, { 60.0, 0.0 } }, control::PathClosure::open);
  const auto drive_for = [&](double duration) { run_for(simulation, duration, [](const auto&) {}); };
  drive_for(8.0);
  simulation.silence_controller(true);
  drive_for(0.6);
  simulation.silence_controller(false);

  simulation.set_gear(control::Gear::drive);
  drive_for(0.2);

  CHECK(simulation.command_gate()->is_stopping());
  CHECK(simulation.guidance().status().gear == control::Gear::park);
}

namespace {
// A vehicle in direct drive behind the direct gate, on a straight route to the east, at its cruise speed.
auto make_gated_simulation(const app::AckermannSetup& setup, const control::Terrain& terrain) -> AckermannSimulation
{
  auto simulation = make_ackermann_simulation(setup);
  simulation.plant().set_terrain(terrain);
  simulation.set_command_gate(app::direct_gate_limits(setup, simulation.config().control_period));
  simulation.follow_waypoints({ { 0.0, 0.0 }, { 300.0, 0.0 } }, control::PathClosure::open);
  return simulation;
}

void drive_for(AckermannSimulation& simulation, double duration)
{
  run_for(simulation, duration, [](const auto&) {});
}
}// namespace

TEST_CASE("Closed loop: when the controller hangs in direct drive, the direct gate stops the vehicle until Drive",
  "[closed_loop][direct_gate]")
{
  const auto setup = GENERATE(shipped::f150(), shipped::x_maxx());
  auto simulation = make_gated_simulation(setup, control::Terrain{});
  const auto& state = simulation.plant().state();
  drive_for(simulation, 12.0);
  const double cruise = setup.speed_profile.cruise_speed;
  REQUIRE(state.speed > 0.85 * cruise);
  REQUIRE_FALSE(simulation.command_gate()->is_stopping());

  simulation.silence_controller(true);
  const double hung_at = state.x;
  const double planned_time = cruise / setup.speed_profile.max_deceleration;
  drive_for(simulation, planned_time + 1.0);

  CHECK(state.speed < 0.01);
  CHECK(state.x - hung_at < 0.5 * cruise * planned_time + 0.8 * cruise);// the timeout and the lag of the brakes
  CHECK(simulation.guidance().status().gear == control::Gear::park);

  simulation.silence_controller(false);
  drive_for(simulation, 2.0);
  CHECK(state.speed < 0.01);

  simulation.set_gear(control::Gear::drive);
  drive_for(simulation, 4.0);
  CHECK(state.speed > 1.0);
  CHECK_FALSE(simulation.command_gate()->is_stopping());
}

TEST_CASE("F-150 closed loop: the direct gate stops the truck on an 18% descent and holds it there",
  "[closed_loop][direct_gate]")
{
  const auto setup = shipped::f150();
  auto simulation = make_gated_simulation(setup, control::Terrain{ .grade_east = -0.18 });
  const auto& state = simulation.plant().state();
  drive_for(simulation, 10.0);
  REQUIRE(state.speed > 4.0);

  simulation.silence_controller(true);
  double top_speed = state.speed;
  run_for(simulation, 9.0, [&](const auto& running) {
    top_speed = std::max(top_speed, running.plant().state().speed);
  });

  CHECK(top_speed < setup.speed_profile.cruise_speed + 1.0);
  CHECK(state.speed < 0.01);
  const double stopped_at = state.x;
  drive_for(simulation, 5.0);
  CHECK(std::abs(state.x - stopped_at) < 0.05);
}

TEST_CASE("F-150 closed loop: without a speed, the direct gate still stops the truck on an 18% descent",
  "[closed_loop][direct_gate]")
{
  const auto setup = shipped::f150();
  auto simulation = make_gated_simulation(setup, control::Terrain{ .grade_east = -0.18 });
  auto limits = app::direct_gate_limits(setup, simulation.config().control_period);
  limits.speed_gain = 0.0;// as if the estimate gave no speed
  simulation.set_command_gate(limits);
  drive_for(simulation, 10.0);

  simulation.silence_controller(true);
  drive_for(simulation, 10.0);

  CHECK(simulation.plant().state().speed < 0.01);
}

TEST_CASE("X-Maxx closed loop: over MAVLink, the estimate is on the clock of the companion and states its quality",
  "[closed_loop][x_maxx][mavlink][estimate]")
{
  auto simulation = make_mavlink_guided_simulation({}, { .offset = 18.0, .rate_error_ppm = 50.0 });
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  double largest_age = 0.0;
  double least_age = 1.0;
  int estimates = 0;
  run_for(simulation, 20.0, [&](const MavlinkGuidedSimulation& sim) {
    if (not sim.last_estimate()) { return; }
    ++estimates;
    const double age = sim.time() - sim.last_estimate()->valid_at;
    largest_age = std::max(largest_age, age);
    least_age = std::min(least_age, age);
  });

  REQUIRE(estimates > 0);
  // The position comes at 25 Hz, and the control period is 50 ms. The stamps are whole milliseconds.
  CHECK(least_age > -0.002);
  CHECK(largest_age < 0.1);
  const auto& last = *simulation.last_estimate();
  CHECK(last.status.position == control::EstimateStatus::aligned);
  CHECK(last.position_standard_deviation() == Approx(0.014).margin(0.001));
  CHECK(last.speed_variance > 0.0);
  CHECK(last.pose_covariance(2, 2) > 0.0);
  CHECK(last.position_resets == 0);
}

TEST_CASE("X-Maxx closed loop: behind its autopilot, a short GNSS outage is dead reckoning, and the truck drives on",
  "[closed_loop][x_maxx][mavlink][estimate]")
{
  auto simulation = make_mavlink_guided_simulation();
  simulation.follow_waypoints(s_curve, control::PathClosure::open);
  REQUIRE(simulation.add_gnss_fault({ .kind = sim::GnssFaultKind::outage, .start = 5.0, .end = 8.0 }));

  bool dead_reckoned = false;
  run_for(simulation, 60.0, [&](const MavlinkGuidedSimulation& sim) {
    const auto& estimate = sim.last_estimate();
    dead_reckoned =
      dead_reckoned or (estimate and estimate->status.position == control::EstimateStatus::dead_reckoning);
  });

  CHECK(dead_reckoned);
  CHECK_FALSE(simulation.guidance().status().emergency_stopped);
  CHECK(simulation.mission()->completed());
}

TEST_CASE("X-Maxx closed loop: behind its autopilot, a long GNSS outage stops the truck",
  "[closed_loop][x_maxx][mavlink][estimate]")
{
  auto simulation = make_mavlink_guided_simulation();
  simulation.follow_waypoints(s_curve, control::PathClosure::open);
  REQUIRE(simulation.add_gnss_fault({ .kind = sim::GnssFaultKind::outage, .start = 5.0 }));

  double speed_at_loss = 0.0;
  run_for(simulation, 5.0, [&](const MavlinkGuidedSimulation& sim) { speed_at_loss = sim.plant().state().speed; });
  run_for(simulation, 15.0);

  CHECK(speed_at_loss > 1.0);
  CHECK(std::abs(simulation.plant().state().speed) < 0.05);
  CHECK_FALSE(simulation.mission()->completed());
}

TEST_CASE("X-Maxx closed loop: over MAVLink, the estimate takes the ground slope from the attitude and has no trend",
  "[closed_loop][x_maxx][mavlink][estimate]")
{
  auto simulation = make_mavlink_guided_simulation();
  simulation.plant().set_terrain({ .grade_east = 0.06, .grade_north = -0.02 });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 0.0 });

  run_for(simulation, 2.0);

  const auto& last = simulation.last_estimate();
  REQUIRE(last.has_value());
  REQUIRE(last->slope.has_value());
  CHECK(last->slope->east == Approx(0.06).margin(1e-4));
  CHECK(last->slope->north == Approx(-0.02).margin(1e-4));
  CHECK_FALSE(last->slope_trend.has_value());
}

TEST_CASE("X-Maxx closed loop: behind its autopilot over MAVLink, reaches every waypoint of an open S-curve",
  "[closed_loop][x_maxx][mavlink]")
{
  auto simulation = make_mavlink_guided_simulation();
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  double max_lateral_error = 0.0;
  double companion_cpu_ms = 0.0;
  bool timed_out = false;
  run_for(simulation, 60.0, [&](const MavlinkGuidedSimulation& sim) {
    max_lateral_error = std::max(max_lateral_error, std::abs(sim.mission()->lateral_error()));
    companion_cpu_ms = std::max(companion_cpu_ms, sim.link().companion_cpu_ms());
    timed_out = timed_out or sim.plant().target_timed_out();
  });

  require_all_waypoints_achieved(simulation, s_curve.size());
  CHECK(simulation.mission()->completed());
  CHECK(max_lateral_error < 0.5);
  CHECK(companion_cpu_ms > 0.0);
  CHECK_FALSE(timed_out);
  CHECK(simulation.link().dropped_frames() == 0);
}

TEST_CASE("X-Maxx closed loop: over MAVLink, the controller measures only what the autopilot streams",
  "[closed_loop][x_maxx][mavlink]")
{
  // No position stream: the companion never learns where the truck is, so it sends no setpoint and the truck stands.
  auto simulation = make_mavlink_guided_simulation({ .position = 0.0 });
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  run_for(simulation, 5.0);

  CHECK(std::abs(simulation.plant().state().speed) < 0.01);
  CHECK(std::abs(simulation.plant().state().x) < 0.01);
}

TEST_CASE("Ackermann closed loop: slows but keeps moving to rejoin a path it is well beside", "[closed_loop]")
{
  // Far past the recovery governor distance. The reference speed is a floor fraction of the planned speed. The vehicle
  // must still move.
  auto simulation = make_ackermann_simulation();
  simulation.reset({ .x = 0.0, .y = -6.0, .yaw = 0.0, .speed = 5.0 });
  simulation.follow_waypoints({ { 0, 0 }, { 100, 0 }, { 200, 0 } }, control::PathClosure::open);

  run_for(simulation, 30.0);

  CHECK(std::abs(simulation.mission()->lateral_error()) < 0.5);
  CHECK(simulation.plant().state().x > 30.0);
}

TEST_CASE("Ackermann closed loop: recovers from a stop wide of a hairpin apex", "[closed_loop]")
{
  // 6.7 m wide of the apex at (94, 20), facing back across the path, at rest.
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
  // At rest, 6.7 m wide of the apex at (94, 20), facing away from the path. Forward driving toward the nearest point of
  // the path takes the vehicle farther off. It must turn around and rejoin farther along.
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
  auto plant = shipped::f150().plant;
  plant.axles.front = control::pose_at(3.1, 0.0, 0.0);
  plant.steering_time_constant = 0.3;
  auto simulation = make_ackermann_simulation(shipped::f150(), plant);
  auto config = simulation.config();
  config.noise = { .position = 0.05, .yaw = 0.01, .speed = 0.05 };
  simulation.set_config(config);
  // The ground estimator knows the tolerance of its noisy speed measurement (three standard deviations).
  auto estimator_config = simulation.ground_estimator().config();
  estimator_config.speed_sensing_tolerance = 0.15;
  simulation.ground_estimator().set_config(estimator_config);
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
  // Mud makes rolling resistance five times larger: nearly all of the 3 m/s² drive. The controller predicts dry ground.
  // It must learn the extra load from its measurements. If it does not, it stays at a crawl, where the unmodeled load
  // cancels its plan.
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
  "Skid-steer closed loop: achieves waypoints despite side slip, lag "
  "and sensor noise",
  "[closed_loop][skid_steer]")
{
  auto plant = shipped::warthog().plant;
  plant.sides.left = control::pose_at(0.0, 0.675, 0.0);
  plant.sides.right = control::pose_at(0.0, -0.675, 0.0);
  plant.side_time_constant = 0.3;
  auto simulation = make_skid_steer_simulation(plant);
  auto config = simulation.config();
  config.noise = { .position = 0.05, .yaw = 0.01, .speed = 0.05 };
  simulation.set_config(config);
  // The ground estimator knows the tolerance of its noisy speed measurement (three standard deviations).
  auto estimator_config = simulation.ground_estimator().config();
  estimator_config.speed_sensing_tolerance = 0.15;
  simulation.ground_estimator().set_config(estimator_config);
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  run_for(simulation, 90.0);

  require_all_waypoints_achieved(simulation, s_curve.size());
}

TEST_CASE(
  "Ackermann closed loop: holds speed up a constant incline, from the current grade or by learning it as a load",
  "[closed_loop][terrain]")
{
  // On a constant grade, the current grade held over the horizon is exact. Thus feedforward of the grade (from a local
  // IMU reading, no map) holds the speed. With no feedforward, the grade is an unmodeled load. The controller learns
  // it from its own speed measurements (offset-free tracking), so the speed also holds.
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
  // Over a sharp ridge the grade reverses at the crest. The current-grade estimate cannot see this in advance. The
  // controller still does much better than with no grade at all.
  const double aware = max_speed_error_crossing(ridge, true);
  const double unaware = max_speed_error_crossing(ridge, false);

  CHECK(aware < unaware);
  CHECK(unaware - aware > 0.4);
}

TEST_CASE("Ackermann closed loop: following the grade's trend from its pitch rate, it holds speed over a ridge better",
  "[closed_loop][terrain]")
{
  // Over the crest the grade falls. With the grade held, the controller keeps the drive of the climb into the descent.
  // With the grade trend from the IMU pitch rate, the controller reduces the drive as the ground falls.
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
  "Skid-steer closed loop: stops at the foot of an impassable slope on its commanded heading, "
  "with the solver still healthy",
  "[closed_loop][skid_steer][terrain]")
{
  auto simulation = make_skid_steer_simulation();
  set_terrain(simulation, { .hills = { { .x = 20.0, .y = 0.0, .height = 15.0, .radius = 8.0 } } });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 3.0 });

  bool solver_always_usable = true;
  double largest_heading_error = 0.0;
  run_for(simulation, 20.0, [&](const SkidSteerSimulation& sim) {
    solver_always_usable = solver_always_usable and control::is_usable(sim.last_output().diagnostics);
    largest_heading_error = std::max(largest_heading_error, std::abs(sim.plant().state().yaw));
  });

  CHECK(simulation.plant().state().x < 20.0);
  CHECK(simulation.plant().state().speed < 0.1);
  CHECK(largest_heading_error < 0.1);
  CHECK(solver_always_usable);
}

TEST_CASE("Skid-steer closed loop: holds its commanded heading before an impassable slope that is not straight ahead",
  "[closed_loop][skid_steer][terrain]")
{
  // A turn away from the slope would lower the grade. A heading command never trades its heading for speed.
  for (const double beside : { 0.02, -0.5, 2.0 }) {
    auto simulation = make_skid_steer_simulation();
    set_terrain(simulation, { .hills = { { .x = 20.0, .y = beside, .height = 15.0, .radius = 8.0 } } });
    simulation.command_heading_speed({ .heading = 0.0, .speed = 3.0 });

    double largest_heading_error = 0.0;
    run_for(simulation, 20.0, [&](const SkidSteerSimulation& sim) {
      largest_heading_error = std::max(largest_heading_error, std::abs(sim.plant().state().yaw));
    });

    CHECK(simulation.plant().state().speed < 0.1);
    CHECK(largest_heading_error < 0.1);
  }
}

TEST_CASE("Ackermann closed loop: learns the grip of unexpected ice from its wheels spinning at launch",
  "[closed_loop][grip]")
{
  // Straight ahead there is no cornering shortfall. Only the wheel-speed sensors show that the tires are at the grip.
  auto simulation = make_ackermann_simulation();
  set_surface(simulation, control::SurfaceField{ .grip = 0.12, .drag = 1.0, .patches = {} });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 8.0 });

  run_for(simulation, 3.0);

  const double ice_grip = shipped::f150().plant.body.traction_coefficient * 0.12 * control::standard_gravity;
  CHECK(simulation.ground().grip.value() < 1.3 * ice_grip);
}

TEST_CASE("Ackermann closed loop: a new route on ice keeps the grip that the vehicle learned", "[closed_loop][grip]")
{
  auto simulation = make_ackermann_simulation();
  set_surface(simulation, control::SurfaceField{ .grip = 0.12, .drag = 1.0, .patches = {} });
  simulation.follow_waypoints({ { 0, 0 }, { 60, 0 } }, control::PathClosure::open);
  run_for(simulation, 5.0);
  const double learned = simulation.ground().grip.value();
  REQUIRE(learned < 1.3 * shipped::f150().plant.body.traction_coefficient * 0.12 * control::standard_gravity);

  simulation.follow_waypoints({ { 0, 0 }, { 80, 0 } }, control::PathClosure::open);

  CHECK(simulation.ground().grip.value() == learned);
}

TEST_CASE("Ackermann closed loop: on ice, after it learns the grip, it swings its heading left and back right with its "
          "front axle gripping",
  "[closed_loop][grip][axle_grip]")
{
  auto simulation = make_ackermann_simulation();
  set_surface(simulation, control::SurfaceField{ .grip = 0.12, .drag = 1.0, .patches = {} });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 4.0 });
  run_for(simulation, 8.0);

  int front_slide_steps = 0;
  const auto count_front_slides = [&](const AckermannSimulation& sim) {
    front_slide_steps += sim.plant().axle_contact_modes().front == sim::ContactMode::grips ? 0 : 1;
  };
  simulation.command_heading_speed({ .heading = 0.6, .speed = 4.0 });
  run_for(simulation, 4.0, count_front_slides);
  simulation.command_heading_speed({ .heading = -0.6, .speed = 4.0 });
  run_for(simulation, 8.0, count_front_slides);

  const double ice_grip = shipped::f150().plant.body.traction_coefficient * 0.12 * control::standard_gravity;
  CHECK(front_slide_steps == 0);
  CHECK(simulation.ground().grip.value() > 0.9 * ice_grip);
  CHECK(simulation.plant().state().yaw == Approx(-0.6).margin(0.1));
}

TEST_CASE("Ackermann closed loop: with its drive sensed, learns the grip of slick ground from its wheels' slip before "
          "they spin",
  "[closed_loop][grip]")
{
  // Slick enough for the cautious launch to use most of the grip, but not all. The tires reach the bend of their curve
  // with no spin, and the slip shows how near the grip they are.
  auto simulation = make_ackermann_simulation();
  set_surface(simulation, control::SurfaceField{ .grip = 0.2, .drag = 1.0, .patches = {} });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 8.0 });

  bool spun = false;
  for (int step = 0; step < 500; ++step) {
    simulation.step();
    const double speed = simulation.plant().state().speed;
    spun = spun or simulation.plant().wheel_speed() - speed > 0.2 + 0.05 * speed;
  }

  const double slick_grip = shipped::f150().plant.body.traction_coefficient * 0.2 * control::standard_gravity;
  CHECK_FALSE(spun);
  CHECK(simulation.ground().grip.value() == Approx(slick_grip).epsilon(0.02));
}

TEST_CASE("Ackermann closed loop: on dry ground, steering reversals do not read as slides", "[closed_loop][grip][imu]")
{
  // The IMU of the X-Maxx is ahead of base_link, so a change of the yaw rate accelerates it across.
  auto simulation = make_ackermann_simulation(shipped::x_maxx());
  simulation.command_heading_speed({ .heading = 0.0, .speed = 4.0 });
  run_for(simulation, 4.0);

  int slides = 0;
  for (const double heading : { 0.6, -0.6, 0.6, -0.6 }) {
    simulation.command_heading_speed({ .heading = heading, .speed = 4.0 });
    run_for(simulation, 1.5, [&](const AckermannSimulation& sim) { slides += sim.ground().sliding ? 1 : 0; });
  }

  CHECK(slides == 0);
}

TEST_CASE("Skid-steer closed loop: learns the grip of unexpected ice from its sides spinning at launch",
  "[closed_loop][grip][skid_steer]")
{
  auto simulation = make_skid_steer_simulation();
  set_surface(simulation, control::SurfaceField{ .grip = 0.12, .drag = 1.0, .patches = {} });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 3.0 });

  run_for(simulation, 3.0);

  const double ice_grip = shipped::warthog().plant.body.traction_coefficient * 0.12 * control::standard_gravity;
  CHECK(simulation.ground().grip.value() < 1.3 * ice_grip);
}

TEST_CASE("Skid-steer closed loop: reports a stall on a slope that it cannot climb, with the grade there",
  "[closed_loop][skid_steer][impasse]")
{
  // The planner does not know the slope, so the reference keeps asking the vehicle to move.
  auto simulation = make_skid_steer_simulation();
  set_terrain(simulation, { .hills = { { .x = 20.0, .y = 0.0, .height = 15.0, .radius = 8.0 } } }, false);
  simulation.follow_waypoints({ { 0, 0 }, { 30, 0 }, { 60, 0 } }, control::PathClosure::open);

  run_for(simulation, 30.0);

  const auto& reports = simulation.impasse_reports();
  REQUIRE(reports.size() == 1);
  const auto& evidence = reports.front().evidence;
  CHECK(evidence.kind == control::ImpasseEvidenceKind::stall);
  CHECK(evidence.traveled < 20.0);
  CHECK(evidence.grade > 0.2);
  CHECK(evidence.learned_grip.has_value());
}

TEST_CASE("Skid-steer closed loop: the planner judges the route ahead of a stall impassable within the learned grip",
  "[closed_loop][skid_steer][impasse]")
{
  // The map shows a 15% climb and dry ground, where the vehicle can climb it. The ground is mud. Holding speed on mud
  // takes most of the grip, and the climb takes more than the drive grip margin leaves.
  auto simulation = make_skid_steer_simulation();
  set_terrain(simulation, { .grade_east = 0.15 });
  set_surface(simulation, control::SurfaceField{ .grip = 0.45, .drag = 5.0, .patches = {} });
  REQUIRE_FALSE(control::find_impasse(
    control::Path::through_waypoints(std::vector<control::Waypoint>{ { 0, 0 }, { 30, 0 }, { 60, 0 } }, control::PathClosure::open),
    simulation.config().speed_profile)
                  .has_value());
  simulation.follow_waypoints({ { 0, 0 }, { 30, 0 }, { 60, 0 } }, control::PathClosure::open);

  run_for(simulation, 30.0);

  const auto& reports = simulation.impasse_reports();
  REQUIRE_FALSE(reports.empty());
  planning::Supervisor supervisor{ true };
  supervisor.judge_reports(simulation);
  REQUIRE(supervisor.verdicts().size() == reports.size());
  const auto& verdict = supervisor.verdicts().front();
  CHECK(verdict.judged());
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::climb);
  CHECK(verdict.impasse->distance >= reports.front().evidence.traveled);
}

TEST_CASE("Skid-steer closed loop: reports no impasse evidence on a path that it can drive",
  "[closed_loop][skid_steer][impasse]")
{
  auto simulation = make_skid_steer_simulation();
  simulation.follow_waypoints(s_curve, control::PathClosure::open);

  run_for(simulation, 40.0);

  CHECK(simulation.impasse_reports().empty());
}

namespace {
// The hardest braking of the true vehicle [m/s²], from its speed change over each `window` [s] while `run` steps it.
template<typename Simulation> auto hardest_braking_over(Simulation& simulation, double seconds, double window = 0.2)
  -> double
{
  double hardest = 0.0;
  double window_start = simulation.time();
  double window_speed = simulation.plant().state().speed;
  run_for(simulation, seconds, [&](const Simulation& sim) {
    if (sim.time() - window_start < window) { return; }
    hardest = std::max(hardest, (window_speed - sim.plant().state().speed) / (sim.time() - window_start));
    window_start = sim.time();
    window_speed = sim.plant().state().speed;
  });
  return hardest;
}
}// namespace

TEST_CASE("Ackermann closed loop: Park while driving stops within the comfort deceleration, holds, and Drive resumes "
          "the route to its end",
  "[closed_loop][gear]")
{
  auto simulation = make_ackermann_simulation();
  const double comfort = simulation.config().speed_profile.max_deceleration;
  simulation.follow_waypoints({ { 0, 0 }, { 60, 0 }, { 120, 0 } }, control::PathClosure::open);
  run_for(simulation, 8.0);
  REQUIRE(simulation.plant().state().speed > 4.0);

  simulation.set_gear(control::Gear::park);
  const double braking = hardest_braking_over(simulation, 12.0);

  // The truck follows planned braking within 20%: its braking for the end of this route reaches 1.17 times the comfort
  // limit too.
  CHECK(braking <= comfort * 1.2);
  CHECK(simulation.guidance().status().parked);
  const auto held_at = simulation.plant().state();
  run_for(simulation, 5.0);
  CHECK(std::hypot(simulation.plant().state().x - held_at.x, simulation.plant().state().y - held_at.y) < 0.05);
  CHECK(simulation.impasse_reports().empty());

  simulation.set_gear(control::Gear::drive);
  run_for(simulation, 40.0);

  CHECK(simulation.guidance().status().arrived);
  require_all_waypoints_achieved(simulation, 3);
}

TEST_CASE("Ackermann closed loop: parked on a slope, it holds where it stands and reports no impasse",
  "[closed_loop][gear]")
{
  auto simulation = make_ackermann_simulation();
  set_terrain(simulation, { .grade_east = 0.15 });
  simulation.follow_waypoints({ { 0, 0 }, { 60, 0 } }, control::PathClosure::open);
  simulation.set_gear(control::Gear::park);

  run_for(simulation, 10.0);

  CHECK(simulation.guidance().status().parked);
  CHECK(std::abs(simulation.plant().state().x) < 0.05);
  CHECK(simulation.impasse_reports().empty());
}

TEST_CASE("Ackermann closed loop: parked facing down a slope, it holds where it stands", "[closed_loop][gear]")
{
  auto simulation = make_ackermann_simulation();
  set_terrain(simulation, { .grade_east = -0.15 });
  simulation.follow_waypoints({ { 0, 0 }, { 60, 0 } }, control::PathClosure::open);
  simulation.set_gear(control::Gear::park);

  run_for(simulation, 10.0);

  CHECK(simulation.guidance().status().parked);
  CHECK(std::abs(simulation.plant().state().x) < 0.05);
}

TEST_CASE("Skid-steer closed loop: parked on a slope, it holds where it stands, on its heading, and reports no impasse",
  "[closed_loop][gear][skid_steer]")
{
  auto simulation = make_skid_steer_simulation();
  set_terrain(simulation, { .grade_north = 0.15 });
  simulation.reset({ .x = 0.0, .y = 0.0, .yaw = 0.3, .speed = 0.0 });
  simulation.follow_waypoints({ { 0, 0 }, { 60, 0 } }, control::PathClosure::open);
  simulation.set_gear(control::Gear::park);

  run_for(simulation, 10.0);

  CHECK(simulation.guidance().status().parked);
  CHECK(std::hypot(simulation.plant().state().x, simulation.plant().state().y) < 0.05);
  CHECK(heading_error(simulation.plant().state(), 0.3) < two_degrees);
  CHECK(simulation.impasse_reports().empty());
}

TEST_CASE("Ackermann closed loop: a route appended before the end drives on through the join and arrives at the new "
          "end",
  "[closed_loop][append]")
{
  auto simulation = make_ackermann_simulation();
  simulation.follow_waypoints({ { 0, 0 }, { 60, 0 } }, control::PathClosure::open);
  while (simulation.plant().state().x < 35.0) { simulation.step(); }

  simulation.append_waypoints({ { 100, 15 }, { 140, 15 } });
  double slowest_at_join = std::numeric_limits<double>::infinity();
  run_for(simulation, 60.0, [&](const AckermannSimulation& sim) {
    if (std::abs(sim.plant().state().x - 60.0) < 5.0) {
      slowest_at_join = std::min(slowest_at_join, sim.plant().state().speed);
    }
  });

  CHECK(slowest_at_join > 2.0);
  CHECK(simulation.guidance().status().arrived);
  const auto& log = simulation.guidance().status().waypoint_log;
  REQUIRE(log.size() == 4);
  for (const auto& entry : log) { CHECK(entry.record.within_tolerance); }
  CHECK((log.back().route == 2 and log.back().index == 1));
}

TEST_CASE("Closed loop: the waypoint score of the true state keeps the waypoints of every route", "[closed_loop][append]")
{
  auto simulation = make_ackermann_simulation();
  simulation.follow_waypoints({ { 0, 0 }, { 40, 0 } }, control::PathClosure::open);
  run_for(simulation, 30.0);
  REQUIRE(simulation.guidance().status().arrived);

  simulation.follow_waypoints({ { 40, 0 }, { 80, 0 } }, control::PathClosure::open);
  while (simulation.plant().state().x < 60.0) { simulation.step(); }
  simulation.append_waypoints({ { 120, 0 } });
  run_for(simulation, 40.0);

  const auto& score = simulation.score_log();
  REQUIRE(score.size() == 5);
  CHECK((score[0].route == 1 and score[0].index == 0));
  CHECK((score[1].route == 1 and score[1].index == 1));
  CHECK((score[2].route == 2 and score[2].index == 0));
  CHECK((score[3].route == 2 and score[3].index == 1));
  CHECK((score[4].route == 3 and score[4].index == 0));
  for (const auto& entry : score) { CHECK(entry.record.within_tolerance); }
}

TEST_CASE("Ackermann closed loop: at the start of a route that runs behind it, turns around and arrives",
  "[closed_loop]")
{
  auto simulation = make_ackermann_simulation();
  simulation.follow_waypoints({ { 0, 0 }, { -20, 25 }, { -50, 25 } }, control::PathClosure::open);

  run_for(simulation, 60.0);

  CHECK(simulation.guidance().status().arrived);
}

TEST_CASE("Skid-steer closed loop: parked while it climbs a slope, it stops and holds where it stopped",
  "[closed_loop][gear][skid_steer]")
{
  auto simulation = make_skid_steer_simulation();
  set_terrain(simulation, { .grade_east = 0.06 });
  simulation.follow_waypoints({ { 0, 0 }, { 60, 0 } }, control::PathClosure::open);
  run_for(simulation, 7.0);
  simulation.set_gear(control::Gear::park);
  while (not simulation.guidance().status().parked) { simulation.step(); }
  const auto stopped = simulation.plant().state();

  run_for(simulation, 10.0);

  CHECK(std::hypot(simulation.plant().state().x - stopped.x, simulation.plant().state().y - stopped.y) < 0.05);
}

namespace {
// The distance that the F-150 covers from 8 m/s cruise to rest after `stop` on a straight route, with a planner that
// knows the flat ground.
auto stopping_distance(const std::function<void(AckermannSimulation&)>& stop) -> double
{
  auto simulation = make_ackermann_simulation();
  set_terrain(simulation, control::Terrain{});
  simulation.follow_waypoints({ { 0, 0 }, { 300, 0 } }, control::PathClosure::open);
  while (simulation.plant().state().speed < 7.5) { simulation.step(); }
  const double start = simulation.plant().state().x;
  stop(simulation);
  run_for(simulation, 15.0);
  REQUIRE(simulation.guidance().status().parked);
  return simulation.plant().state().x - start;
}
}// namespace

TEST_CASE("Ackermann closed loop: an emergency stop at speed stops in a shorter distance than Park and holds",
  "[closed_loop][estop]")
{
  const double parked = stopping_distance([](AckermannSimulation& simulation) { simulation.set_gear(control::Gear::park); });
  const double stopped = stopping_distance([](AckermannSimulation& simulation) { simulation.emergency_stop(); });

  CHECK(stopped < 0.75 * parked);
}

namespace {
// How far short of a keep-out zone the outline stops, when Park and the zone come at `speed` with the outline `gap` [m]
// from the zone. Negative: in the zone.
template<typename Simulation>
auto park_short_of_zone(Simulation simulation, const control::Chassis& chassis, double speed, double gap) -> double
{
  set_terrain(simulation, control::Terrain{});
  simulation.follow_waypoints({ { 0, 0 }, { 300, 0 } }, control::PathClosure::open);
  while (simulation.plant().state().speed < speed) {
    simulation.step();
    REQUIRE(simulation.time() < 60.0);
  }
  const auto outline = control::footprint_of(chassis);
  const double front = std::ranges::max(outline.outline, {}, &costmap::Point::x).x;
  const double edge = simulation.plant().state().x + front + gap;
  simulation.set_zones(
    { { "zone", costmap::ZoneKind::keep_out, { { edge, -10 }, { edge + 20, -10 }, { edge + 20, 10 }, { edge, 10 } } } },
    outline);
  simulation.set_gear(control::Gear::park);
  run_for(simulation, 15.0);
  REQUIRE(simulation.guidance().status().parked);
  return edge - front - simulation.plant().state().x;
}
}// namespace

// From 7.9 m/s with the drive on, the F-150 needs 9.8 m to stop with all its brakes, and 26 m in comfort.
TEST_CASE("F-150 closed loop: Park stops short of a keep-out zone nearer than a comfortable stop",
  "[closed_loop][gear][zones]")
{
  const auto& setup = shipped::f150();
  CHECK(park_short_of_zone(make_ackermann_simulation(setup), setup.plant.chassis, 7.9, 10.5) > 0.0);
}

TEST_CASE("X-Maxx closed loop: Park stops short of a keep-out zone nearer than a comfortable stop",
  "[closed_loop][gear][zones]")
{
  const auto& setup = shipped::x_maxx();
  CHECK(park_short_of_zone(make_ackermann_simulation(setup), setup.plant.chassis, 3.9, 4.7) > 0.0);
}

TEST_CASE("Warthog closed loop: Park stops short of a keep-out zone nearer than a comfortable stop",
  "[closed_loop][gear][zones]")
{
  CHECK(park_short_of_zone(make_skid_steer_simulation(), shipped::warthog().plant.chassis, 3.4, 4.6) > 0.0);
}

TEST_CASE("Closed loop: solves that keep failing engage the emergency stop, which then holds the vehicle",
  "[closed_loop][estop]")
{
  auto simulation = make_ackermann_simulation();
  simulation.follow_waypoints({ { 0, 0 }, { 300, 0 } }, control::PathClosure::open);
  run_for(simulation, 6.0);
  // From now on, the acceleration limit is below the deceleration limit: no input fits, and every solve fails.
  auto config = simulation.controller().config();
  config.longitudinal.max_acceleration = -2.0 * config.longitudinal.max_deceleration;
  simulation.controller().set_config(config);

  run_for(simulation, 20.0);

  const auto& status = simulation.guidance().status();
  CHECK(status.emergency_stopped);
  REQUIRE(status.emergency_stop_cause.has_value());
  CHECK(*status.emergency_stop_cause == control::EmergencyStopCause::solver_failures);
  CHECK(status.parked);
}
