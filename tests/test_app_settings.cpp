#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include <variant>

#include "app/app_settings.hpp"
#include "app/knobs.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;
using control::VehicleState;
using app::AppSettings;
using app::apply_settings;
using app::KnobRegistry;
using app::make_simulation;
using app::SkidSteerSimulation;
using app::VehicleKind;

namespace {
auto settings_with(const std::string& vehicle) -> AppSettings
{
  auto settings = shipped::settings();
  settings.vehicle = vehicle;
  return settings;
}

auto skid_steer_of(AppSettings& settings) -> app::SkidSteerSetup&
{
  return std::get<app::SkidSteerSetup>(settings.vehicles.at("warthog").setup);
}

auto ackermann_of(AppSettings& settings, const std::string& name) -> app::AckermannSetup&
{
  return std::get<app::AckermannSetup>(settings.vehicles.at(name).setup);
}
}// namespace

TEST_CASE("A new skid-steer simulation takes the slip lead of the settings")
{
  auto settings = settings_with("warthog");
  skid_steer_of(settings).drive.slip_lead = 0.4;

  auto simulation = make_simulation(settings, VehicleState{});

  REQUIRE(std::holds_alternative<SkidSteerSimulation>(simulation));
  CHECK(std::get<SkidSteerSimulation>(simulation).drive().params().slip_lead == Approx(0.4));
}

TEST_CASE("The slip_lead knob sets the slip lead of a running skid-steer drive")
{
  auto settings = settings_with("warthog");
  auto simulation = make_simulation(settings, VehicleState{});
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "slip_lead", 0.3));
  auto& skid_steer = std::get<SkidSteerSimulation>(simulation);
  apply_settings(skid_steer, settings);

  CHECK(skid_steer.drive().params().slip_lead == Approx(0.3));
}

TEST_CASE("The Ackermann knobs have no slip_lead knob")
{
  const KnobRegistry registry;

  CHECK(registry.find(VehicleKind::ackermann, "slip_lead") == nullptr);
}

TEST_CASE("A new simulation takes the guidance settings of the active vehicle")
{
  auto settings = settings_with("warthog");
  skid_steer_of(settings).guidance.cross_track_deadband = 0.3;
  ackermann_of(settings, "f150").guidance.cross_track_deadband = 2.0;

  auto simulation = make_simulation(settings, VehicleState{});

  REQUIRE(std::holds_alternative<SkidSteerSimulation>(simulation));
  CHECK(std::get<SkidSteerSimulation>(simulation).guidance().params().cross_track_deadband == Approx(0.3));
}

TEST_CASE("The waypoint_tolerance knob sets the tolerance of the active vehicle only")
{
  auto settings = settings_with("warthog");
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "waypoint_tolerance", 0.25));

  CHECK(skid_steer_of(settings).guidance.waypoint_tolerance == Approx(0.25));
  CHECK(ackermann_of(settings, "f150").guidance.waypoint_tolerance == Approx(1.0));
}

TEST_CASE("The X-Maxx is a named Ackermann vehicle of its own")
{
  const auto settings = settings_with("x_maxx");
  CHECK(app::active_kind(settings) == VehicleKind::ackermann);
  CHECK(app::vehicle_label(settings) == "x_maxx");
}

TEST_CASE("A new X-Maxx simulation is an Ackermann simulation with the X-Maxx setup")
{
  auto settings = settings_with("x_maxx");
  ackermann_of(settings, "x_maxx").guidance.cross_track_deadband = 0.3;
  ackermann_of(settings, "f150").guidance.cross_track_deadband = 2.0;

  auto simulation = make_simulation(settings, VehicleState{});

  REQUIRE(std::holds_alternative<app::AckermannSimulation>(simulation));
  CHECK(std::get<app::AckermannSimulation>(simulation).guidance().params().cross_track_deadband == Approx(0.3));
}

TEST_CASE("A guided X-Maxx drives behind the autopilot and has its own label")
{
  auto settings = settings_with("x_maxx");
  ackermann_of(settings, "x_maxx").drive.kind = app::AckermannDrive::guided;

  auto simulation = make_simulation(settings, VehicleState{});

  CHECK(std::holds_alternative<app::GuidedAckermannSimulation>(simulation));
  CHECK(app::vehicle_label(settings) == "x_maxx_guided");
}

TEST_CASE("Only a vehicle with an autopilot is offered in a direct and a guided form")
{
  std::vector<std::string> names;
  for (const auto& choice : app::vehicle_choices(shipped::settings())) { names.push_back(choice.name); }
  CHECK(names == std::vector<std::string>{ "f150", "warthog", "x_maxx", "x_maxx_guided" });
}

TEST_CASE("The choice of a vehicle sets the vehicle and its drive")
{
  auto settings = shipped::settings();

  REQUIRE(app::choose_vehicle(settings, "x_maxx_guided"));
  CHECK(settings.vehicle == "x_maxx");
  CHECK(app::vehicle_label(settings) == "x_maxx_guided");

  REQUIRE(app::choose_vehicle(settings, "x_maxx"));
  CHECK(app::vehicle_label(settings) == "x_maxx");

  REQUIRE(app::choose_vehicle(settings, "f150"));
  CHECK_FALSE(app::choose_vehicle(settings, "f150_guided"));
  CHECK(settings.vehicle == "f150");
}

TEST_CASE("The Ackermann knobs of the X-Maxx set the X-Maxx setup only")
{
  auto settings = settings_with("x_maxx");
  const auto car_wheelbase = ackermann_of(settings, "f150").controller_model.wheelbase;
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "model_wheelbase", 0.5));

  CHECK(ackermann_of(settings, "x_maxx").controller_model.wheelbase == Approx(0.5));
  CHECK(ackermann_of(settings, "f150").controller_model.wheelbase == Approx(car_wheelbase));
}

TEST_CASE("The plant_wheelbase knob moves the front axle and its wheels together")
{
  auto settings = settings_with("f150");
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "plant_wheelbase", 3.2));

  const auto& axles = ackermann_of(settings, "f150").plant.axles;
  CHECK(axles.front.translation().x() == Approx(3.2));
  CHECK(axles.front_left.translation().x() == Approx(3.2));
  CHECK(axles.front_right.translation().x() == Approx(3.2));
}

TEST_CASE("The planner's ground carries the tipping geometry of the vehicle's frames")
{
  auto settings = settings_with("f150");
  settings.terrain_aware_prediction = true;
  const auto config = app::simulation_config(settings, ackermann_of(settings, "f150"));

  REQUIRE(config.speed_profile.ground.has_value());
  REQUIRE(config.speed_profile.ground->tipping.has_value());
  const auto limits = config.speed_profile.ground->tipping->limits();
  CHECK(limits.downhill == Approx(std::atan((3.6932 - 2.105) / 0.8)));
  CHECK(limits.sideways == Approx(std::atan(0.86233 / 0.8)).epsilon(0.01));
}
