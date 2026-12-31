// Drives the X-Maxx with the same controller, course and seed on two plants: the axle model (AckermannPlant) and the
// sprung body (MujocoAckermannPlant). Prints one line of CSV for each drive.
// Usage: compare_plants [sensor set] [seconds]

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <limits>
#include <numbers>
#include <string>
#include <utility>

#include "app/app_settings.hpp"
#include "app/configuration.hpp"
#include "app/scenarios.hpp"
#include "control/thread_cpu_time.hpp"
#include "sim/mujoco_ackermann_plant.hpp"

using MujocoSimulation =
  sim::ClosedLoopSimulation<sim::MujocoAckermannPlant, app::AckermannVehicle::Controller, app::AckermannVehicle::GroundEstimator>;

template<> struct app::VehicleTypeOfSimulation<MujocoSimulation>
{
  using type = app::AckermannVehicle;
};

namespace {

struct Drive
{
  std::string scenario;
  std::string terrain;
  std::string surface;
};

struct Result
{
  double most_lateral{};// [m]
  double squared_lateral{};
  double most_speed_error{};// [m/s]
  double grip{};// the mean of the learned grip in the second half of the drive
  double least_grip{ std::numeric_limits<double>::infinity() };
  double resistance{};// [m/s²] the mean of the learned load in the second half
  double most_tilt{};// [deg]
  double most_roll_back{};// [m/s]
  int samples{};
  int late_samples{};
  int grip_samples{};
  int wheels_up{};// the control cycles with a wheel off the ground
  int solver_failures{};
  bool emergency_stopped{};
  std::size_t waypoints{};
  std::size_t missed{};
  double first_lap{ std::nan("") };// [s]
  double cpu{};// [s]
};

template<typename Simulation> auto make_simulation(const app::AppSettings& settings) -> Simulation
{
  const auto& setup = app::active_ackermann_setup(settings);
  using Plant = std::remove_cvref_t<decltype(std::declval<Simulation>().plant())>;
  Simulation simulation{ app::simulation_config(settings, setup),
    Plant{ app::simulated_plant(setup), {}, app::active_terrain(settings), app::active_surface(settings) },
    app::AckermannVehicle::Controller{ app::prediction_model(setup), setup.mpc },
    app::AckermannVehicle::GroundEstimator{
      app::prediction_model(setup), app::ground_estimator_config<app::AckermannVehicle>(setup) } };
  simulation.set_command_gate(app::direct_gate_limits(setup, simulation.config().control_period));
  app::install_local_ground(simulation, settings);
  app::install_local_map(simulation, settings);
  app::install_zones(simulation, settings);
  app::install_ground_recorder(simulation, settings);
  return simulation;
}

// The wheels of MujocoAckermannPlant take a part of the motor drive when the truck accelerates. Those of AckermannPlant
// take it only when they slip.
auto with_wheels_that_spin_up(app::AppSettings settings) -> app::AppSettings
{
  auto& setup = app::active_ackermann_setup(settings);
  setup.ground_estimator.wheel_inertia_ratio = setup.plant.tires.wheel_inertia_ratio;
  return settings;
}

// The estimator predicts how far the body leans from the gradients of the vehicle file. The springs of
// MujocoAckermannPlant follow from the frequency in that file, and its body leans by these gradients instead: measured
// in steady turns and in steady braking.
auto with_gradients_of_the_sprung_body(app::AppSettings settings) -> app::AppSettings
{
  auto& suspension = app::active_ackermann_setup(settings).plant.chassis.suspension;
  suspension.roll_gradient = 0.0105;
  suspension.pitch_gradient = 0.011;
  return settings;
}

template<typename Simulation> void record(Result& result, const Simulation& simulation, bool late)
{
  const double lateral = std::abs(simulation.errors().lateral);
  result.most_lateral = std::max(result.most_lateral, lateral);
  result.squared_lateral += lateral * lateral;
  result.most_speed_error = std::max(result.most_speed_error, std::abs(simulation.errors().speed));
  result.solver_failures += is_usable(simulation.last_output().diagnostics.status) ? 0 : 1;
  result.most_roll_back = std::max(result.most_roll_back, -simulation.plant().state().speed);
  ++result.samples;
  const auto ground = simulation.ground();
  if (ground.grip) { result.least_grip = std::min(result.least_grip, *ground.grip); }
  if (late) {
    result.resistance += ground.resistance;
    ++result.late_samples;
    if (ground.grip) {
      result.grip += *ground.grip;
      ++result.grip_samples;
    }
  }
  if constexpr (requires { simulation.plant().wheel_loads(); }) {
    result.most_tilt = std::max(result.most_tilt, simulation.plant().tilt() * 180.0 / std::numbers::pi);
    result.wheels_up += std::ranges::any_of(simulation.plant().wheel_loads(), [](double load) { return load <= 0.0; });
  }
}

template<typename Simulation> auto drive(const app::AppSettings& settings, const Drive& course, double duration) -> Result
{
  auto simulation = make_simulation<Simulation>(settings);
  const auto* scenario = app::find_scenario(settings.scenarios, course.scenario);
  simulation.reset(app::start_pose(*scenario));
  control::Course route{ scenario->waypoints, scenario->closure, simulation.speed_profile() };
  route.set_most_offset(scenario->most_offset);
  simulation.follow_course(std::move(route));

  Result result;
  const double started = control::thread_cpu_ms();
  for (int step = 0; simulation.time() < duration; ++step) {
    simulation.step();
    if (step % simulation.control_interval_steps() != 0) { continue; }
    record(result, simulation, simulation.time() > 0.5 * duration);
    (void)simulation.take_ground_readings();
    if (simulation.mission()->completed() and simulation.plant().state().speed < 0.05) { break; }
  }
  result.cpu = 1e-3 * (control::thread_cpu_ms() - started);
  result.emergency_stopped = simulation.guidance().status().emergency_stopped;
  for (const auto& waypoint : simulation.mission()->history()) {
    ++result.waypoints;
    result.missed += waypoint.within_tolerance ? 0 : 1;
    if (waypoint.lap == 1 and std::isnan(result.first_lap)) { result.first_lap = waypoint.time; }
  }
  return result;
}

void print(const Drive& course, const char* plant, const Result& result)
{
  std::printf("%s,%s,%s,%s,%.3f,%.3f,%.2f,%zu,%zu,%.1f,%.2f,%.2f,%.3f,%.1f,%.2f,%d,%d,%d,%.2f\n",
    course.scenario.c_str(),
    course.terrain.c_str(),
    course.surface.c_str(),
    plant,
    result.most_lateral,
    std::sqrt(result.squared_lateral / std::max(1, result.samples)),
    result.most_speed_error,
    result.waypoints,
    result.missed,
    result.first_lap,
    result.grip_samples > 0 ? result.grip / result.grip_samples : std::nan(""),
    result.least_grip,
    result.resistance / std::max(1, result.late_samples),
    result.most_tilt,
    result.most_roll_back,
    result.wheels_up,
    result.solver_failures,
    result.emergency_stopped ? 1 : 0,
    result.cpu);
  std::fflush(stdout);
}

}// namespace

auto main(int argc, char** argv) -> int
try {
  auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  settings.vehicle = "x_maxx";
  settings.sensor_set = argc > 1 ? argv[1] : "perfect";
  const double duration = argc > 2 ? std::atof(argv[2]) : 60.0;
  std::puts("scenario,terrain,surface,plant,most_lateral_m,rms_lateral_m,most_speed_error,waypoints,missed,first_lap_s,"
            "late_grip,least_grip,late_resistance,most_tilt_deg,most_roll_back,cycles_wheel_up,solver_failures,"
            "emergency_stop,cpu_s");
  for (const auto* surface : { "dry", "ice" }) {
    for (const auto* terrain : { "flat", "rolling_hills", "incline" }) {
      for (const auto* scenario : { "s_curve", "circuit", "hairpins" }) {
        settings.terrain = terrain;
        settings.surface = surface;
        const Drive course{ .scenario = scenario, .terrain = terrain, .surface = surface };
        const auto sprung = with_wheels_that_spin_up(with_gradients_of_the_sprung_body(settings));
        print(course, "axles", drive<app::AckermannSimulation>(settings, course, duration));
        print(course, "mujoco", drive<MujocoSimulation>(sprung, course, duration));
      }
    }
  }
  return EXIT_SUCCESS;
} catch (const std::exception& error) {
  std::fprintf(stderr, "error: %s\n", error.what());
  return EXIT_FAILURE;
}
