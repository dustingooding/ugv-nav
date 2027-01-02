#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>
#include <variant>
#include <vector>

#include "app/app_settings.hpp"
#include "shipped_vehicles.hpp"

// Each vehicle with its shipped settings drives a path twice at its speed in reverse: with its nose ahead, and with its
// tail ahead. base_link is on the path in both drives.
namespace {
using control::TravelDirection;

struct PathCase
{
  std::string name;
  std::vector<control::Waypoint> waypoints;
};

struct DriveResult
{
  double most_error{};// [m] the largest distance of base_link from the path
  double mean_error{};// [m] root mean square
  double most_speed{};// [m/s] along the travel
  bool arrived{ false };
};

// [m] The tightest turn that the plan of an Ackermann vehicle uses. The Warthog turns on any radius.
auto turning_radius(const std::string& vehicle) -> double
{
  constexpr double warthog_radius{ 3.0 };
  return vehicle == "warthog" ? warthog_radius : shipped::ackermann_setup(vehicle).speed_profile.turning_radius;
}

auto line() -> PathCase { return { .name = "line", .waypoints = { { 0.0, 0.0 }, { 10.0, 0.0 }, { 20.0, 0.0 } } }; }

// Three quarters of a circle to the left, from the origin to the east.
auto arc(double radius) -> PathCase
{
  PathCase path{ .name = "arc", .waypoints = {} };
  constexpr int pieces = 18;
  for (int i = 0; i <= pieces; ++i) {
    const double angle = 1.5 * std::numbers::pi * i / pieces;
    path.waypoints.push_back({ radius * std::sin(angle), radius * (1.0 - std::cos(angle)) });
  }
  return path;
}

auto settings_for(const std::string& vehicle, const std::string& surface, const std::string& terrain) -> app::AppSettings
{
  auto settings = shipped::settings();
  settings.vehicle = vehicle;
  settings.surface = surface;
  settings.terrain = terrain;
  std::visit([](auto& setup) { setup.speed_profile.cruise_speed = setup.plant.longitudinal.max_reverse_speed; },
    settings.vehicles.at(vehicle).setup);
  return settings;
}

template<typename Simulation>
auto drive_path(Simulation& simulation, const PathCase& path, TravelDirection direction) -> DriveResult
{
  simulation.set_travel_direction(direction);
  simulation.follow_waypoints(path.waypoints, control::PathClosure::open);
  DriveResult result;
  double squares = 0.0;
  int count = 0;
  constexpr double longest{ 90.0 };// [s]
  while (simulation.time() < longest and not simulation.guidance().status().arrived) {
    simulation.step();
    const double error = std::abs(simulation.mission()->lateral_error());
    result.most_error = std::max(result.most_error, error);
    result.most_speed = std::max(result.most_speed, control::sign_of(direction) * simulation.plant().state().speed);
    squares += error * error;
    ++count;
  }
  result.mean_error = std::sqrt(squares / count);
  result.arrived = simulation.guidance().status().arrived;
  return result;
}

auto drive(const app::AppSettings& settings, const PathCase& path, TravelDirection direction) -> DriveResult
{
  const double yaw = direction == TravelDirection::reverse ? std::numbers::pi : 0.0;
  auto simulation = app::make_simulation(settings, { .yaw = yaw });
  return std::visit(
    [&](auto& active) -> DriveResult {
      if constexpr (requires { active.set_travel_direction(direction); }) {
        return drive_path(active, path, direction);
      } else {
        return {};
      }
    },
    simulation);
}

// Compares the two drives of a path. `margin` [m] is how much farther from the path the vehicle can go in reverse, and
// `least_speed` the part of its top speed that it must reach.
void check_reverse_against_forward(const app::AppSettings& settings, const PathCase& path, double margin, double least_speed = 0.9)
{
  CAPTURE(settings.vehicle, settings.surface, settings.terrain, path.name);
  const auto forward = drive(settings, path, TravelDirection::forward);
  const auto reverse = drive(settings, path, TravelDirection::reverse);

  CHECK(forward.arrived);
  CHECK(reverse.arrived);
  CHECK(reverse.most_error <= forward.most_error + margin);
  CHECK(reverse.mean_error <= forward.mean_error + margin);
  const double top_speed = std::visit(
    [](const auto& setup) { return setup.speed_profile.cruise_speed; }, settings.vehicles.at(settings.vehicle).setup);
  CHECK(reverse.most_speed > least_speed * top_speed);
  CHECK(reverse.most_speed < 1.1 * top_speed);
}
}// namespace

TEST_CASE("In reverse, each vehicle follows a line and an arc as closely as forward at the same speed",
  "[closed_loop][reverse]")
{
  const std::string vehicle = GENERATE("f150", "x_maxx", "warthog");
  const std::string surface = GENERATE("dry", "wet");
  const std::string terrain = GENERATE("flat", "incline");
  const auto settings = settings_for(vehicle, surface, terrain);

  check_reverse_against_forward(settings, line(), 0.02);
  check_reverse_against_forward(settings, arc(turning_radius(vehicle)), 0.02);
}

// The simulated truck cannot back up faster than the speed of this path. The I term of the autopilot then does not run
// down, and the truck brakes late at the end of the arc. So the truck has the same top speed forward here.
TEST_CASE("In reverse behind its autopilot, the X-Maxx follows a line and an arc as closely as forward",
  "[closed_loop][reverse][mavlink]")
{
  using enum app::PlantModel;
  // On MuJoCo and wet ground, the truck does not climb out of the arc on the incline, forward and in reverse.
  const auto [plant_model, surface] = GENERATE(table<app::PlantModel, std::string>(
    { { built_in, "dry" }, { built_in, "wet" }, { mujoco, "dry" } }));
  const std::string terrain = GENERATE("flat", "incline");
  CAPTURE(app::to_string(plant_model));
  auto settings = settings_for("x_maxx", surface, terrain);
  auto& setup = std::get<app::AckermannSetup>(settings.vehicles.at("x_maxx").setup);
  setup.drive.kind = app::AckermannDrive::guided;
  setup.plant.longitudinal.max_speed = setup.plant.longitudinal.max_reverse_speed;
  settings.plant_model = plant_model;

  check_reverse_against_forward(settings, line(), 0.02);
  check_reverse_against_forward(settings, arc(turning_radius("x_maxx")), 0.02);
}

// The margin is wider here. On MuJoCo, the slip angles of the axles make the driven front wheels of a truck that turns
// roll a little faster in reverse and a little slower forward. The X-Maxx takes that for a slip of its wheels and learns
// too little grip on the arc.
TEST_CASE("In reverse, the trucks on MuJoCo follow a line and an arc nearly as closely as forward",
  "[closed_loop][reverse][mujoco]")
{
  const std::string vehicle = GENERATE("f150", "x_maxx");
  const std::string terrain = GENERATE("flat", "incline");
  auto settings = settings_for(vehicle, "dry", terrain);
  settings.plant_model = app::PlantModel::mujoco;

  check_reverse_against_forward(settings, line(), 0.05);
  check_reverse_against_forward(settings, arc(turning_radius(vehicle)), 0.05);
}

TEST_CASE("In reverse on its own sensors, each vehicle follows a line and an arc nearly as closely as forward",
  "[closed_loop][reverse][sensors]")
{
  const std::string vehicle = GENERATE("f150", "x_maxx", "warthog");
  const std::string sensors = GENERATE("rtk", "rtk_degraded", "low_cost");
  CAPTURE(sensors);
  auto settings = settings_for(vehicle, "dry", "incline");
  settings.sensor_set = sensors;
  // [m] The errors of the fixes wander, and differ between the two drives.
  const double margin = sensors == "rtk" ? 0.1 : 1.0;
  // A correction of the position puts the vehicle beside its path, and it drives back to the path more slowly.
  constexpr double least_speed = 0.8;

  check_reverse_against_forward(settings, line(), margin, least_speed);
  check_reverse_against_forward(settings, arc(turning_radius(vehicle)), margin, least_speed);
}

TEST_CASE("In reverse, the filter of the autopilot takes over from the navigation filter without a jump of the speed",
  "[closed_loop][reverse][sensors]")
{
  const std::string vehicle = GENERATE("f150", "x_maxx", "warthog");
  CAPTURE(vehicle);
  auto settings = settings_for(vehicle, "dry", "flat");
  settings.sensor_set = "rtk";
  auto any = app::make_simulation(settings, { .yaw = std::numbers::pi });
  std::visit(
    [](auto& simulation) {
      if constexpr (requires { simulation.set_travel_direction(TravelDirection::reverse); }) {
        simulation.set_travel_direction(TravelDirection::reverse);
        simulation.follow_waypoints(line().waypoints, control::PathClosure::open);
        while (simulation.time() < 8.0) { simulation.step(); }
        REQUIRE(simulation.plant().state().speed < -0.9);

        simulation.set_silent_sensors({ sim::VehicleSensor::navigation_filter });
        while (simulation.time() < 40.0 and not simulation.guidance().status().arrived) {
          simulation.step();
          if (simulation.time() > 8.5) { REQUIRE(simulation.uses_backup_filter()); }
          const auto& estimate = simulation.last_estimate();
          REQUIRE(std::abs(estimate->state.speed - simulation.plant().state().speed) < 0.3);
        }
        CHECK(simulation.guidance().status().arrived);
        CHECK_FALSE(simulation.guidance().status().emergency_stopped);
      }
    },
    any);
}
