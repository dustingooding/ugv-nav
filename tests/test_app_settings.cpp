#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <stdexcept>
#include <variant>

#include "app/app_settings.hpp"
#include "app/knobs.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;
using control::VehicleState;
using app::AckermannSimulation;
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

TEST_CASE("The grip_margin knob sets the margin of the running controller and of the plan")
{
  auto settings = settings_with("warthog");
  auto simulation = make_simulation(settings, VehicleState{});
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "grip_margin", 0.7));
  auto& skid_steer = std::get<SkidSteerSimulation>(simulation);
  apply_settings(skid_steer, settings);

  CHECK(skid_steer.controller().config().grip_margin == Approx(0.7));
  const auto plan = app::simulation_config(settings, skid_steer_of(settings)).speed_profile;
  REQUIRE(plan.ground.has_value());
  CHECK(plan.ground->drive_grip_margin == Approx(0.7));
}

TEST_CASE("The grip learning knobs set the grip estimator of a running simulation")
{
  auto settings = settings_with("warthog");
  auto simulation = make_simulation(settings, VehicleState{});
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "grip_drop_time_constant", 0.4));
  REQUIRE(registry.apply(settings, "grip_recovery_rate", 0.1));
  REQUIRE(registry.apply(settings, "grip_caution_rate", 0.8));
  REQUIRE(registry.apply(settings, "grip_probe_rate", 1.5));
  REQUIRE(registry.apply(settings, "grip_probe_fraction", 0.6));
  auto& skid_steer = std::get<SkidSteerSimulation>(simulation);
  apply_settings(skid_steer, settings);

  const auto& grip = skid_steer.ground_estimator().config().grip;
  CHECK(grip.drop_time_constant == Approx(0.4));
  CHECK(grip.recovery_rate == Approx(0.1));
  CHECK(grip.caution_rate == Approx(0.8));
  CHECK(grip.probe_rate == Approx(1.5));
  CHECK(grip.probe_fraction == Approx(0.6));
}

TEST_CASE("The slip angle knobs set the ground estimator of a running Ackermann simulation")
{
  auto settings = settings_with("x_maxx");
  auto simulation = make_simulation(settings, VehicleState{});
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "slip_angle_margin", 1.5));
  REQUIRE(registry.apply(settings, "slip_angle_change_time_constant", 0.2));
  auto& ackermann = std::get<AckermannSimulation>(simulation);
  apply_settings(ackermann, settings);

  const auto& slip_angle = ackermann.ground_estimator().config().slip_angle;
  CHECK(slip_angle.margin == Approx(1.5));
  CHECK(slip_angle.change_time_constant == Approx(0.2));
}

TEST_CASE("The guidance knobs set the guidance of a running simulation")
{
  auto settings = settings_with("warthog");
  auto simulation = make_simulation(settings, VehicleState{});
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "cross_track_deadband", 0.4));
  REQUIRE(registry.apply(settings, "recovery_distance", 3.0));
  REQUIRE(registry.apply(settings, "recovery_speed_floor", 0.3));
  REQUIRE(registry.apply(settings, "lethal_margin", 1.5));
  REQUIRE(registry.apply(settings, "slowing_position_deviation", 1.2));
  REQUIRE(registry.apply(settings, "most_position_deviation", 3.5));
  auto& skid_steer = std::get<SkidSteerSimulation>(simulation);
  apply_settings(skid_steer, settings);

  const auto& guidance = skid_steer.guidance().params();
  CHECK(guidance.cross_track_deadband == Approx(0.4));
  CHECK(guidance.recovery_distance == Approx(3.0));
  CHECK(guidance.recovery_speed_floor == Approx(0.3));
  CHECK(guidance.lethal_margin == Approx(1.5));
  CHECK(guidance.slowing_position_deviation == Approx(1.2));
  CHECK(guidance.most_position_deviation == Approx(3.5));
}

TEST_CASE("The brake reaction, found ground and filter gate knobs reach a running simulation")
{
  auto settings = settings_with("warthog");
  auto simulation = make_simulation(settings, VehicleState{});
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "brake_reaction_time", 1.1));
  REQUIRE(registry.apply(settings, "better_ground_share", 0.4));
  REQUIRE(registry.apply(settings, "better_learned_share", 0.2));
  REQUIRE(registry.apply(settings, "worse_ground_share", 0.7));
  REQUIRE(registry.apply(settings, "filter_position_gate", 7.0));
  REQUIRE(registry.apply(settings, "filter_wheel_gate", 4.0));
  auto& skid_steer = std::get<SkidSteerSimulation>(simulation);
  apply_settings(skid_steer, settings);

  CHECK(skid_steer.guidance().params().brake_reaction_time == Approx(1.1));
  CHECK(skid_steer.guidance().params().better_ground_share == Approx(0.4));
  CHECK(skid_steer.guidance().params().better_learned_share == Approx(0.2));
  CHECK(skid_steer.guidance().params().worse_ground_share == Approx(0.7));
  CHECK(skid_steer.config().filter_tuning.position_gate.most_deviations == Approx(7.0));
  CHECK(skid_steer.config().filter_tuning.wheel_gate_deviations == Approx(4.0));
}

TEST_CASE("No knob lowers the least grip, which is a safety floor")
{
  const KnobRegistry registry;

  CHECK(registry.find(VehicleKind::ackermann, "least_grip") == nullptr);
  CHECK(registry.find(VehicleKind::skid_steer, "least_grip") == nullptr);
}

TEST_CASE("The traversability knobs set the costs of the planner's map and of the local map")
{
  const KnobRegistry registry;
  auto settings = shipped::settings();

  CHECK(registry.apply(settings, "cost_risk", 1.5));
  CHECK(registry.apply(settings, "unknown_ground_grip", 0.7));
  CHECK(registry.apply(settings, "unknown_ground_drag", 2.0));

  CHECK(settings.costmap.planner.ground.risk == 1.5);
  CHECK(settings.costmap.planner.ground.unknown.grip == 0.7);
  CHECK(settings.costmap.planner.ground.unknown.drag == 2.0);
}

TEST_CASE("The impasse knobs set the impasse evidence of a running simulation")
{
  auto settings = settings_with("warthog");
  auto simulation = make_simulation(settings, VehicleState{});
  const KnobRegistry registry;

  REQUIRE(registry.apply(settings, "impasse_stall_time", 8.0));
  REQUIRE(registry.apply(settings, "impasse_stall_distance", 0.7));
  REQUIRE(registry.apply(settings, "impasse_slide_growth", 0.9));
  auto& skid_steer = std::get<SkidSteerSimulation>(simulation);
  apply_settings(skid_steer, settings);

  const auto& impasse = skid_steer.guidance().params().impasse;
  CHECK(impasse.stall_time == Approx(8.0));
  CHECK(impasse.stall_distance == Approx(0.7));
  CHECK(impasse.slide_growth == Approx(0.9));
}

TEST_CASE("Each shipped vehicle has its knobs within their ranges")
{
  const KnobRegistry registry;
  for (const auto& [name, vehicle] : shipped::settings().vehicles) {
    const auto settings = settings_with(name);
    for (const auto& knob : registry.knobs(app::kind_of(vehicle))) {
      INFO(name << " " << knob.key);
      CHECK(knob.get(settings) >= knob.min);
      CHECK(knob.get(settings) <= knob.max);
    }
  }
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

TEST_CASE("A guided X-Maxx has the command gate by default, and its knobs reach the running gate")
{
  auto settings = settings_with("x_maxx");
  auto& setup = ackermann_of(settings, "x_maxx");
  setup.drive.kind = app::AckermannDrive::guided;
  auto simulation = make_simulation(settings, VehicleState{});
  auto& guided = std::get<app::GuidedAckermannSimulation>(simulation);

  REQUIRE(guided.command_gate().has_value());
  const auto limits = guided.command_gate()->limits();
  CHECK(limits.most_speed == setup.speed_profile.cruise_speed);
  CHECK(limits.most_reverse_speed == setup.plant.longitudinal.max_reverse_speed);
  CHECK(limits.stop_deceleration == setup.speed_profile.max_deceleration);
  CHECK(limits.most_yaw_rate == app::autopilot_params(setup).turn_rate_max);
  CHECK(limits.period == guided.config().control_period);

  const KnobRegistry registry;
  REQUIRE(registry.apply(settings, "gate_command_timeout", 0.5));
  REQUIRE(registry.apply(settings, "gate_most_yaw_acceleration", 20.0));
  app::apply_settings(guided, settings);
  CHECK(guided.command_gate()->limits().command_timeout == 0.5);
  CHECK(guided.command_gate()->limits().most_yaw_acceleration == 20.0);
}

TEST_CASE("An F-150 and an X-Maxx in direct drive have the direct gate by default, and its knobs reach the running gate")
{
  const std::string name = GENERATE("f150", "x_maxx");
  auto settings = settings_with(name);
  const auto& setup = ackermann_of(settings, name);
  auto simulation = make_simulation(settings, VehicleState{});
  auto& direct = std::get<app::AckermannSimulation>(simulation);

  REQUIRE(direct.command_gate().has_value());
  const auto limits = direct.command_gate()->limits();
  CHECK(limits.most_drive == setup.plant.longitudinal.max_acceleration);
  CHECK(limits.most_braking == setup.plant.longitudinal.max_deceleration);
  CHECK(limits.most_turn == setup.plant.steering.max_steering_angle);
  CHECK(limits.most_turn_rate >= setup.plant.steering.max_steering_rate);
  CHECK(limits.stop_deceleration == setup.speed_profile.max_deceleration);
  CHECK(limits.rest_speed == setup.guidance.stopped_speed);
  CHECK(limits.period == direct.config().control_period);

  const KnobRegistry registry;
  REQUIRE(registry.apply(settings, "direct_gate_timeout", 0.5));
  REQUIRE(registry.apply(settings, "direct_gate_speed_allowance", 0.6));
  REQUIRE(registry.apply(settings, "direct_gate_speed_gain", 3.0));
  REQUIRE(registry.apply(settings, "direct_gate_turn_rate_margin", 2.0));
  app::apply_settings(direct, settings);
  const auto changed = direct.command_gate()->limits();
  CHECK(changed.timeout == 0.5);
  CHECK(changed.speed_allowance == 0.6);
  CHECK(changed.speed_gain == 3.0);
  CHECK(changed.most_turn_rate == 2.0 * setup.plant.steering.max_steering_rate);
}

TEST_CASE("A vehicle is offered with each of its drives and on each plant that it states")
{
  std::vector<std::string> names;
  for (const auto& choice : app::vehicle_choices(shipped::settings())) { names.push_back(choice.name); }
  CHECK(names
        == std::vector<std::string>{
          "f150", "f150_mujoco", "warthog", "x_maxx", "x_maxx_guided", "x_maxx_mujoco", "x_maxx_guided_mujoco" });
}

TEST_CASE("The choice of a vehicle sets the vehicle, its drive and its plant")
{
  auto settings = shipped::settings();

  REQUIRE(app::choose_vehicle(settings, "x_maxx_guided"));
  CHECK(settings.vehicle == "x_maxx");
  CHECK(app::vehicle_label(settings) == "x_maxx_guided");

  REQUIRE(app::choose_vehicle(settings, "x_maxx_mujoco"));
  CHECK(settings.plant_model == app::PlantModel::mujoco);
  CHECK(app::vehicle_label(settings) == "x_maxx_mujoco");

  REQUIRE(app::choose_vehicle(settings, "x_maxx"));
  CHECK(app::vehicle_label(settings) == "x_maxx");

  REQUIRE(app::choose_vehicle(settings, "x_maxx_mujoco"));
  REQUIRE(app::choose_vehicle(settings, "f150"));
  CHECK(settings.plant_model == app::PlantModel::built_in);
  CHECK_FALSE(app::choose_vehicle(settings, "f150_guided"));
  CHECK_FALSE(app::choose_vehicle(settings, "warthog_mujoco"));
  CHECK(settings.vehicle == "f150");
  REQUIRE(app::choose_vehicle(settings, "f150_mujoco"));
  CHECK(settings.plant_model == app::PlantModel::mujoco);
  CHECK(app::vehicle_label(settings) == "f150_mujoco");
}

TEST_CASE("The F-150 drives on MuJoCo")
{
  auto settings = settings_with("f150");
  settings.plant_model = app::PlantModel::mujoco;
  CHECK(std::holds_alternative<app::MujocoAckermannSimulation>(make_simulation(settings, {})));
}

TEST_CASE("The plant model of the settings selects the simulation of the X-Maxx")
{
  auto settings = settings_with("x_maxx");
  settings.plant_model = app::PlantModel::mujoco;
  CHECK(std::holds_alternative<app::MujocoAckermannSimulation>(make_simulation(settings, {})));
  app::active_ackermann_setup(settings).drive.kind = app::AckermannDrive::guided;
  CHECK(std::holds_alternative<app::GuidedMujocoAckermannSimulation>(make_simulation(settings, {})));
}

TEST_CASE("A vehicle that states no sprung body does not drive on MuJoCo")
{
  auto settings = settings_with("warthog");
  settings.plant_model = app::PlantModel::mujoco;
  CHECK_THROWS_AS(make_simulation(settings, {}), std::invalid_argument);
}

TEST_CASE("On MuJoCo, the control side knows the lean of the sprung body, the spin-up of its wheels and where they roll")
{
  const auto* vehicle = GENERATE("f150", "x_maxx");
  auto settings = settings_with(vehicle);
  const auto& setup = ackermann_of(settings, vehicle);
  settings.plant_model = app::PlantModel::mujoco;
  auto any = make_simulation(settings, {});
  auto& simulation = std::get<app::MujocoAckermannSimulation>(any);

  const auto knows_the_body = [&] {
    CHECK(simulation.config().suspension.roll_gradient == setup.sprung_body->roll_gradient);
    CHECK(simulation.config().suspension.pitch_gradient == setup.sprung_body->pitch_gradient);
    CHECK(simulation.ground_estimator().config().wheel_inertia_ratio == setup.plant.tires.wheel_inertia_ratio);
    CHECK(simulation.ground_estimator().config().rolling_resistance_in_wheels);
    CHECK(simulation.ground_estimator().config().air_drag > 0.0);
  };
  knows_the_body();
  apply_settings(simulation, settings);
  knows_the_body();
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
