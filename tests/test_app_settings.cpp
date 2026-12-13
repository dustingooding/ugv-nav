#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <variant>

#include "app/app_settings.hpp"
#include "app/knobs.hpp"

using Catch::Approx;
using control::VehicleState;
using app::AppSettings;
using app::apply_settings;
using app::KnobRegistry;
using app::make_simulation;
using app::SkidSteerSimulation;
using app::VehicleKind;

TEST_CASE("A new skid-steer simulation takes the slip lead of the settings")
{
  AppSettings settings;
  settings.vehicle = VehicleKind::skid_steer;
  settings.skid_steer.drive.slip_lead = 0.4;

  auto simulation = make_simulation(settings, VehicleState{});

  REQUIRE(std::holds_alternative<SkidSteerSimulation>(simulation));
  CHECK(std::get<SkidSteerSimulation>(simulation).drive().params().slip_lead == Approx(0.4));
}

TEST_CASE("The slip_lead knob sets the slip lead of a running skid-steer drive")
{
  AppSettings settings;
  settings.vehicle = VehicleKind::skid_steer;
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
  AppSettings settings;
  settings.vehicle = VehicleKind::skid_steer;
  settings.skid_steer.guidance.cross_track_deadband = 0.3;
  settings.ackermann.guidance.cross_track_deadband = 2.0;

  auto simulation = make_simulation(settings, VehicleState{});

  REQUIRE(std::holds_alternative<SkidSteerSimulation>(simulation));
  CHECK(std::get<SkidSteerSimulation>(simulation).guidance().params().cross_track_deadband == Approx(0.3));
}

TEST_CASE("The waypoint_tolerance knob sets the tolerance of the active vehicle only")
{
  AppSettings settings;
  settings.vehicle = VehicleKind::skid_steer;
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "waypoint_tolerance", 0.25));

  CHECK(settings.skid_steer.guidance.waypoint_tolerance == Approx(0.25));
  CHECK(settings.ackermann.guidance.waypoint_tolerance == Approx(1.0));
}

TEST_CASE("The X-Maxx is a vehicle kind of its own")
{
  CHECK(app::parse_vehicle_kind("x_maxx") == VehicleKind::x_maxx);
  CHECK(std::string{ app::to_string(VehicleKind::x_maxx) } == "x_maxx");
}

TEST_CASE("A new X-Maxx simulation is an Ackermann simulation with the X-Maxx setup")
{
  AppSettings settings;
  settings.vehicle = VehicleKind::x_maxx;
  settings.x_maxx.guidance.cross_track_deadband = 0.3;
  settings.ackermann.guidance.cross_track_deadband = 2.0;

  auto simulation = make_simulation(settings, VehicleState{});

  REQUIRE(std::holds_alternative<app::AckermannSimulation>(simulation));
  CHECK(std::get<app::AckermannSimulation>(simulation).guidance().params().cross_track_deadband == Approx(0.3));
}

TEST_CASE("A guided X-Maxx drives behind the autopilot and has its own label")
{
  AppSettings settings;
  settings.vehicle = VehicleKind::x_maxx;
  settings.x_maxx.drive.kind = app::AckermannDrive::guided;

  auto simulation = make_simulation(settings, VehicleState{});

  CHECK(std::holds_alternative<app::GuidedAckermannSimulation>(simulation));
  CHECK(app::vehicle_label(settings) == "x_maxx_guided");
}

TEST_CASE("The Ackermann knobs of the X-Maxx set the X-Maxx setup only")
{
  AppSettings settings;
  settings.vehicle = VehicleKind::x_maxx;
  const auto car_wheelbase = settings.ackermann.controller_model.wheelbase;
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "model_wheelbase", 0.5));

  CHECK(settings.x_maxx.controller_model.wheelbase == Approx(0.5));
  CHECK(settings.ackermann.controller_model.wheelbase == Approx(car_wheelbase));
}
