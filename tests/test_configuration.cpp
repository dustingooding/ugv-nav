#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <filesystem>
#include <fstream>

#include "app/configuration.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using config::ConfigError;
using config::Json;

namespace {
auto minimal_car() -> Json { return Json::parse(R"({ "type": "ackermann", "plant": { "body": { "mass": 1000.0 } } })"); }

auto car_setup(const Json& document) -> app::AckermannSetup
{
  return std::get<app::AckermannSetup>(app::resolve_vehicle(document, "car").setup);
}

// A file in a fresh scratch directory under the build tree's temporary directory.
auto write_file(const std::filesystem::path& path, const std::string& text) -> std::filesystem::path
{
  std::filesystem::create_directories(path.parent_path());
  std::ofstream{ path } << text;
  return path;
}

auto scratch_directory(const std::string& name) -> std::filesystem::path
{
  const auto directory = std::filesystem::temp_directory_path() / ("ugv_nav_config_" + name);
  std::filesystem::remove_all(directory);
  std::filesystem::create_directories(directory);
  return directory;
}
}// namespace

TEST_CASE("The controller's copies of plant values follow the plant")
{
  const auto setup = car_setup(minimal_car());

  REQUIRE(setup.mpc.axle_grip.has_value());
  CHECK(setup.mpc.axle_grip->mass == Approx(1000.0));
  CHECK(setup.ground_estimator.grip.nominal == Approx(setup.plant.body.traction_coefficient * control::standard_gravity));
  CHECK(setup.mpc.longitudinal.max_speed == Approx(setup.plant.longitudinal.max_speed));
  CHECK(setup.controller_model.wheelbase == Approx(control::wheelbase(setup.plant.axles)));
}

TEST_CASE("A stated controller value wins over the one derived from the plant")
{
  auto document = minimal_car();
  document["mpc"] = Json::parse(R"({ "axle_grip": { "mass": 800.0 } })");
  document["model"] = Json::parse(R"({ "wheelbase": 2.5 })");

  const auto setup = car_setup(document);

  CHECK(setup.mpc.axle_grip->mass == Approx(800.0));
  CHECK(setup.mpc.axle_grip->front_brake_share == Approx(setup.plant.front_brake_share));
  CHECK(setup.controller_model.wheelbase == Approx(2.5));
}

TEST_CASE("The ground estimator takes the limits and the axle layout of the MPC")
{
  auto document = minimal_car();
  document["mpc"] = Json::parse(R"({ "axle_grip": { "mass": 800.0 }, "longitudinal": { "max_acceleration": 1.25 } })");

  const auto config = app::ground_estimator_config<app::AckermannVehicle>(car_setup(document));

  REQUIRE(config.axle_grip.has_value());
  CHECK(config.axle_grip->mass == Approx(800.0));
  CHECK(config.longitudinal.max_acceleration == Approx(1.25));
}

TEST_CASE("The MPC section refuses a key of the ground estimator")
{
  auto document = minimal_car();
  document["mpc"] = Json::parse(R"({ "grip": { "initial": 1.5 } })");

  CHECK_THROWS_WITH(car_setup(document), ContainsSubstring("mpc.grip") and ContainsSubstring("unknown key"));
}

TEST_CASE("The rejoining turn radius of an Ackermann vehicle follows its model unless stated")
{
  auto document = minimal_car();
  document["model"] = Json::parse(R"({ "wheelbase": 2.0, "max_steering_angle": 0.5 })");
  CHECK(car_setup(document).speed_profile.turning_radius == Approx(2.0 / std::tan(0.4)));

  document["speed_profile"] = Json::parse(R"({ "turning_radius": 9.0 })");
  CHECK(car_setup(document).speed_profile.turning_radius == Approx(9.0));
}

TEST_CASE("The minimum turning radius of an Ackermann vehicle is its full lock unless stated")
{
  auto document = minimal_car();
  document["model"] = Json::parse(R"({ "wheelbase": 2.0, "max_steering_angle": 0.5 })");
  CHECK(car_setup(document).speed_profile.min_turning_radius == Approx(2.0 / std::tan(0.5)));

  document["speed_profile"] = Json::parse(R"({ "min_turning_radius": 6.0 })");
  CHECK(car_setup(document).speed_profile.min_turning_radius == Approx(6.0));
}

TEST_CASE("The planner's turn tolerance is the waypoint tolerance unless stated")
{
  auto document = minimal_car();
  document["guidance"] = Json::parse(R"({ "waypoint_tolerance": 0.7 })");
  CHECK(car_setup(document).speed_profile.turn_tolerance == Approx(0.7));

  document["speed_profile"] = Json::parse(R"({ "turn_tolerance": 1.5 })");
  CHECK(car_setup(document).speed_profile.turn_tolerance == Approx(1.5));
}

TEST_CASE("A skid-steer can pivot: it has no minimum turning radius")
{
  const auto vehicle = app::resolve_vehicle(Json::parse(R"({ "type": "skid_steer" })"), "skid");
  CHECK(std::get<app::SkidSteerSetup>(vehicle.setup).speed_profile.min_turning_radius == 0.0);
}

TEST_CASE("The skid-steer model follows the sides of the plant")
{
  const auto vehicle = app::resolve_vehicle(
    Json::parse(R"({ "type": "skid_steer", "plant": { "sides": { "left": { "xyz": [0, 0.8, 0] }, "right": { "xyz": [0, -0.8, 0] } } } })"),
    "skid");
  const auto& setup = std::get<app::SkidSteerSetup>(vehicle.setup);

  CHECK(setup.controller_model.track_width == Approx(1.6));
  REQUIRE(setup.ground_estimator.side_grip.has_value());
  CHECK(control::track_width(setup.ground_estimator.side_grip->sides) == Approx(1.6));
}

TEST_CASE("A vehicle needs a known type")
{
  CHECK_THROWS_WITH(app::resolve_vehicle(Json::parse(R"({ "plant": {} })"), "vehicles.car"),
    ContainsSubstring("vehicles.car.type"));
  CHECK_THROWS_WITH(app::resolve_vehicle(Json::parse(R"({ "type": "hovercraft" })"), "vehicles.car"),
    ContainsSubstring("hovercraft"));
}

TEST_CASE("An unknown key in a vehicle is refused with its full path")
{
  auto document = minimal_car();
  document["plant"]["body"]["mas"] = 3.0;
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "vehicles.car"), ContainsSubstring("vehicles.car.plant.body.mas"));

  document = minimal_car();
  document["controller"] = Json::object();
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "vehicles.car"), ContainsSubstring("vehicles.car.controller"));
}

TEST_CASE("A vehicle on axles refuses the grip layout of sides")
{
  auto document = minimal_car();
  document["ground_estimator"] = Json::parse(R"({ "side_grip": { "mass": 800.0 } })");
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "vehicles.car"),
    ContainsSubstring("vehicles.car.ground_estimator.side_grip"));
}

TEST_CASE("A vehicle on sides refuses the grip layout of axles")
{
  const auto document = Json::parse(R"({ "type": "skid_steer", "mpc": { "axle_grip": { "mass": 800.0 } } })");
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "vehicles.skid"), ContainsSubstring("vehicles.skid.mpc.axle_grip"));
}

TEST_CASE("A vehicle does not state whether it is speed-driven: its drive tells")
{
  auto document = minimal_car();
  document["ground_estimator"] = Json::parse(R"({ "speed_driven": true })");
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "vehicles.car"),
    ContainsSubstring("vehicles.car.ground_estimator.speed_driven"));
}

TEST_CASE("The sides of a skid-steer are speed-driven with no key for it")
{
  const auto vehicle = app::resolve_vehicle(Json::parse(R"({ "type": "skid_steer" })"), "skid");
  CHECK(app::ground_estimator_config<app::SkidSteerVehicle>(std::get<app::SkidSteerSetup>(vehicle.setup)).speed_driven);
}

TEST_CASE("Only a vehicle with an autopilot can drive guided")
{
  auto document = minimal_car();
  document["drive"] = Json::parse(R"({ "kind": "guided" })");
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "vehicles.car"), ContainsSubstring("vehicles.car.drive.kind"));

  document["drive"]["has_autopilot"] = true;
  CHECK_NOTHROW(app::resolve_vehicle(document, "vehicles.car"));
}

TEST_CASE("A bad autopilot override is refused when the vehicle loads")
{
  auto document = minimal_car();
  document["drive"] =
    Json::parse(R"({ "kind": "guided", "has_autopilot": true, "autopilot": { "speed": { "q": 1.0 } } })");
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "car"), ContainsSubstring("car.drive.autopilot.speed.q"));
}

TEST_CASE("Limits of the command gate that are not usable are refused when the vehicle loads")
{
  auto document = minimal_car();
  document["drive"] = Json::parse(R"({ "kind": "guided", "has_autopilot": true })");
  CHECK_NOTHROW(app::resolve_vehicle(document, "car"));
  document["drive"]["command_gate"]["command_timeout"] = 0.0;
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "car"), ContainsSubstring("car.drive.command_gate"));
}

TEST_CASE("Limits of the direct gate that are not usable are refused when the vehicle loads")
{
  auto document = minimal_car();
  document["drive"] = Json::parse(R"({ "direct_gate": { "speed_gain": 1.0 } })");
  CHECK_NOTHROW(app::resolve_vehicle(document, "car"));
  document["drive"]["direct_gate"]["timeout"] = 0.0;
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "car"), ContainsSubstring("car.drive.direct_gate"));
}

TEST_CASE("An autopilot override applies over the derived autopilot tuning")
{
  auto document = minimal_car();
  document["drive"] = Json::parse(R"({ "kind": "guided", "has_autopilot": true,
    "autopilot": { "turn_max_g": 0.3, "speed": { "imax": 0.5 } } })");
  const auto setup = car_setup(document);

  const auto autopilot = app::autopilot_params(setup);
  const auto tuned = sim::tuned_autopilot(setup.plant, setup.speed_profile.cruise_speed);

  CHECK(autopilot.turn_max_g == Approx(0.3));
  CHECK(autopilot.speed.imax == Approx(0.5));
  CHECK(autopilot.speed.p == Approx(tuned.speed.p));
}

TEST_CASE("A scenario file is a closed or open list of waypoints")
{
  const auto scenario = app::resolve_scenario("loop", Json::parse(R"({ "closed": true, "points": [[0, 0], [10, 0], [10, 10]] })"), "loop");
  CHECK(scenario.closure == control::PathClosure::closed);
  CHECK(scenario.waypoints.size() == 3);
  CHECK_THROWS_AS(app::resolve_scenario("short", Json::parse(R"({ "points": [[0, 0]] })"), "short"), ConfigError);
}

TEST_CASE("The configuration document holds each preset file under the stem of its name")
{
  const auto root = scratch_directory("stems");
  write_file(root / "settings.json", R"({ "vehicle": "truck" })");
  write_file(root / "vehicles" / "truck.json", R"({ "type": "ackermann" // with a comment
  })");
  write_file(root / "terrains" / "bump.json", R"({ "hills": [] })");

  const auto document = app::load_configuration_document({ .root = root });

  CHECK(document.at("vehicle") == "truck");
  CHECK(document.at("vehicles").at("truck").at("type") == "ackermann");
  CHECK(document.at("terrains").contains("bump"));
  CHECK(document.at("surfaces").empty());
}

TEST_CASE("Overlays apply in order, and assignments apply after them")
{
  const auto root = scratch_directory("layers");
  write_file(root / "vehicles" / "truck.json", R"({ "type": "ackermann", "plant": { "body": { "mass": 10.0 } } })");
  const auto heavy = write_file(root / "overlays" / "heavy.json", R"({ "vehicles": { "truck": { "plant": { "body": { "mass": 13.0 } } } } })");
  const auto heavier = write_file(root / "overlays" / "heavier.json", R"({ "vehicles": { "truck": { "plant": { "body": { "mass": 15.0 } } } } })");

  const auto mass = [&](const app::ConfigSources& sources) {
    return app::load_configuration_document(sources).at("vehicles").at("truck").at("plant").at("body").at("mass").get<double>();
  };

  CHECK(mass({ .root = root, .overlays = { heavy, heavier }, .assignments = {} }) == 15.0);
  CHECK(mass({ .root = root, .overlays = { heavier, heavy }, .assignments = {} }) == 13.0);
  CHECK(mass({ .root = root, .overlays = { heavy }, .assignments = { "vehicles.truck.plant.body.mass=20" } }) == 20.0);
}

TEST_CASE("A plant value from an overlay reaches the controller's copy")
{
  const auto root = scratch_directory("derive_after_merge");
  write_file(root / "vehicles" / "truck.json", R"({ "type": "ackermann", "plant": { "body": { "mass": 10.0 } } })");

  const auto document =
    app::load_configuration_document({ .root = root, .overlays = {}, .assignments = { "vehicles.truck.plant.body.mass=13" } });
  const auto setup = car_setup(document.at("vehicles").at("truck"));

  CHECK(setup.mpc.axle_grip->mass == Approx(13.0));
}

TEST_CASE("A missing overlay is refused with its name")
{
  CHECK_THROWS_WITH(app::load_configuration_document({ .root = scratch_directory("missing"), .overlays = { "no/such/overlay.json" }, .assignments = {} }),
    ContainsSubstring("no/such/overlay.json"));
}

TEST_CASE("The shipped configuration loads every vehicle and preset")
{
  const auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });

  CHECK(settings.vehicle == "f150");
  CHECK(settings.vehicles.contains("x_maxx"));
  CHECK(app::kind_of(settings.vehicles.at("warthog")) == app::VehicleKind::skid_steer);
  CHECK(app::find_terrain(settings.terrains, "steep_hill") != nullptr);
  CHECK(app::find_surface(settings.surfaces, "ice_patches") != nullptr);
  CHECK(app::find_scenario(settings.scenarios, "hairpins") != nullptr);
}

TEST_CASE("The exported configuration loads to the same settings")
{
  auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  settings.vehicle = "x_maxx";
  std::get<app::AckermannSetup>(settings.vehicles.at("x_maxx").setup).mpc.weights.turn_rate = 7.5;

  const auto exported = app::settings_to_document(settings);
  const auto reloaded = app::settings_from_document(exported);

  CHECK(app::settings_to_document(reloaded) == exported);
  CHECK(std::get<app::AckermannSetup>(reloaded.vehicles.at("x_maxx").setup).mpc.weights.turn_rate == 7.5);
}

TEST_CASE("The model of the plant and the sprung body of a vehicle read back as they were written")
{
  auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  settings.plant_model = app::PlantModel::mujoco;
  settings.vehicle = "x_maxx";
  std::get<app::AckermannSetup>(settings.vehicles.at("x_maxx").setup).sprung_body->wheels.wheel_mass = 0.7;

  const auto reloaded = app::settings_from_document(app::settings_to_document(settings));

  CHECK(reloaded.plant_model == app::PlantModel::mujoco);
  CHECK(std::get<app::AckermannSetup>(reloaded.vehicles.at("x_maxx").setup).sprung_body->wheels.wheel_mass == 0.7);
}

TEST_CASE("A vehicle has a solid rear axle on MuJoCo only when its file states one")
{
  auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  const auto axle_of = [&](const app::AppSettings& of, const char* name) {
    return std::get<app::AckermannSetup>(of.vehicles.at(name).setup).sprung_body->wheels.solid_rear_axle;
  };
  CHECK_FALSE(axle_of(settings, "x_maxx").has_value());
  REQUIRE(axle_of(settings, "f150").has_value());

  std::get<app::AckermannSetup>(settings.vehicles.at("f150").setup).sprung_body->wheels.solid_rear_axle->spring_spacing = 1.2;
  const auto reloaded = app::settings_from_document(app::settings_to_document(settings));

  CHECK(axle_of(reloaded, "f150")->spring_spacing == 1.2);
  CHECK_FALSE(axle_of(reloaded, "x_maxx").has_value());
}

TEST_CASE("The shipped settings simulate the vehicle with the built-in plant")
{
  const auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  CHECK(settings.plant_model == app::PlantModel::built_in);
}

TEST_CASE("A skid-steer refuses a sprung body")
{
  const auto document = Json::parse(R"({ "type": "skid_steer", "sprung_body": {} })");
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "vehicles.skid"), ContainsSubstring("vehicles.skid.sprung_body"));
}

TEST_CASE("The settings refuse an unknown key, and names that no vehicle or preset has")
{
  auto document = app::load_configuration_document({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });

  auto unknown_key = document;
  unknown_key["vehicel"] = "x_maxx";
  CHECK_THROWS_WITH(app::settings_from_document(unknown_key), ContainsSubstring("vehicel"));

  auto unknown_vehicle = document;
  unknown_vehicle["vehicle"] = "tank";
  CHECK_THROWS_WITH(app::settings_from_document(unknown_vehicle), ContainsSubstring("tank"));

  auto unknown_terrain = document;
  unknown_terrain["terrain"] = "volcano";
  CHECK_THROWS_WITH(app::settings_from_document(unknown_terrain), ContainsSubstring("volcano"));
}

TEST_CASE("A new vehicle is one more file")
{
  const auto root = scratch_directory("new_vehicle");
  std::filesystem::copy(app::shipped_config_root(), root, std::filesystem::copy_options::recursive);
  write_file(root / "vehicles" / "heavy_truck.json",
    R"({ "type": "ackermann", "label": "Heavy truck", "plant": { "body": { "mass": 9000.0 } } })");

  const auto settings = app::load_settings({ .root = root, .overlays = {}, .assignments = { "vehicle=heavy_truck" } });

  CHECK(settings.vehicle == "heavy_truck");
  CHECK(app::active_ackermann_setup(settings).mpc.axle_grip->mass == Approx(9000.0));
}

TEST_CASE("Every shipped overlay applies to the shipped configuration")
{
  const auto overlays = app::shipped_config_root() / "overlays";
  REQUIRE(std::filesystem::is_directory(overlays));
  for (const auto& entry : std::filesystem::directory_iterator{ overlays }) {
    INFO(entry.path().string());
    CHECK_NOTHROW(app::load_settings({ .root = app::shipped_config_root(), .overlays = { entry.path() }, .assignments = {} }));
  }
}

TEST_CASE("The heavy-payload overlay gives the X-Maxx controller a mass that differs from the plant")
{
  const auto settings = app::load_settings({ .root = app::shipped_config_root(),
    .overlays = { app::shipped_config_root() / "overlays" / "x_maxx_heavy_payload.json" },
    .assignments = {} });
  const auto& x_maxx = std::get<app::AckermannSetup>(settings.vehicles.at("x_maxx").setup);

  CHECK(x_maxx.plant.body.mass == Approx(13.12));
  CHECK(x_maxx.mpc.axle_grip->mass == Approx(11.62));
}

TEST_CASE("The simulated vehicle differs from the plant only in the values of actual_plant")
{
  auto document = minimal_car();
  document["actual_plant"] = Json::parse(R"({ "body": { "mass": 1100.0 } })");
  const auto setup = car_setup(document);

  CHECK(app::simulated_plant(setup).body.mass == Approx(1100.0));
  CHECK(app::simulated_plant(setup).body.drag_area == setup.plant.body.drag_area);
  CHECK(setup.plant.body.mass == Approx(1000.0));
  CHECK(setup.mpc.axle_grip->mass == Approx(1000.0));
  CHECK(app::prediction_model(setup).body.mass == Approx(1000.0));
}

TEST_CASE("The state estimator section of a vehicle reaches the simulation, and is written back")
{
  const auto settings = app::load_settings({ .root = app::shipped_config_root(),
    .overlays = {},
    .assignments = { "vehicles.f150.state_estimator.filter.wheel_gate_deviations=4.5",
      "vehicles.f150.state_estimator.filter.position_gate.most_deviations=7",
      "vehicles.f150.state_estimator.backup_switch.silence=0.2" } });

  const auto config =
    app::simulation_config(settings, std::get<app::AckermannSetup>(settings.vehicles.at("f150").setup));

  CHECK(config.filter_tuning.wheel_gate_deviations == Approx(4.5));
  CHECK(config.filter_tuning.position_gate.most_deviations == Approx(7.0));
  CHECK(config.estimate_switch.silence == Approx(0.2));
  const auto written = app::settings_to_document(settings)["vehicles"]["f150"]["state_estimator"];
  CHECK(written["filter"]["wheel_gate_deviations"] == 4.5);
  CHECK(written["backup_switch"]["silence"] == 0.2);
}

TEST_CASE("The simulation drives the actual plant, also after a change of the settings")
{
  auto settings = app::load_settings({ .root = app::shipped_config_root(),
    .overlays = {},
    .assignments = { "vehicles.f150.actual_plant.body.mass=2600" } });
  auto simulation = app::make_simulation(settings, {});
  const auto mass = [&] {
    return std::visit([](const auto& active) { return app::vehicle_of(active).params().body.mass; }, simulation);
  };
  CHECK(mass() == Approx(2600.0));

  std::visit([&](auto& active) { app::apply_settings(active, settings); }, simulation);

  CHECK(mass() == Approx(2600.0));
}

TEST_CASE("A bad value of actual_plant is refused with its path when the vehicle loads")
{
  auto document = minimal_car();
  document["actual_plant"] = Json::parse(R"({ "body": { "mas": 1.0 } })");
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "car"), ContainsSubstring("car.actual_plant.body.mas"));

  document["actual_plant"] = Json::parse(R"({ "chassis": { "imu": { "xyz": [0.0, 0.0, 1.0] } } })");
  CHECK_THROWS_WITH(app::resolve_vehicle(document, "car"), ContainsSubstring("car.actual_plant.chassis.imu"));
}

TEST_CASE("A terrain or surface preset states the confidence of its map, 0.6 unless stated")
{
  const auto terrain = app::resolve_terrain("hill", Json::parse(R"({ "confidence": 0.9, "hills": [] })"), "terrains.hill");
  CHECK(terrain.confidence == Approx(0.9));
  const auto surface = app::resolve_surface("dry", Json::parse(R"({ "grip": 1.0 })"), "surfaces.dry");
  CHECK(surface.confidence == Approx(0.6));
}

TEST_CASE("The grip scale of a surface reaches its base, its patches and its strips")
{
  const control::SurfaceField surface{ .grip = 1.0,
    .patches = { { .grip = 0.5 } },
    .strips = { { .points = { { 0.0, 0.0 }, { 1.0, 0.0 } }, .grip = 0.4 } } };

  const auto scaled = app::grip_scaled(surface, 0.5);

  CHECK(scaled.grip == Approx(0.5));
  CHECK(scaled.patches[0].grip == Approx(0.25));
  CHECK(scaled.strips[0].grip == Approx(0.2));
}

TEST_CASE("A negative width or edge of a surface strip is refused with its path")
{
  CHECK_THROWS_WITH(
    app::resolve_surface("stream", Json::parse(R"({ "strips": [ { "width": -1 } ] })"), "surfaces.stream"),
    ContainsSubstring("surfaces.stream.strips[0].width"));
  CHECK_THROWS_WITH(
    app::resolve_surface("stream", Json::parse(R"({ "strips": [ {}, { "edge": -1 } ] })"), "surfaces.stream"),
    ContainsSubstring("surfaces.stream.strips[1].edge"));
}

TEST_CASE("The shipped stream runs along the route of its mission, with dry ground beside it")
{
  const auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  const auto* stream = app::find_surface(settings.surfaces, "stream");
  REQUIRE(stream != nullptr);

  for (const double x : { 30.0, 50.0, 70.0 }) {
    CHECK(stream->surface.at(x, 10.0).grip < 0.5);
    CHECK(stream->surface.at(x, 8.65).grip > 0.95);// 2.5 widths of an X-Maxx beside the route
  }
}

TEST_CASE("A preset confidence outside 0 to 1 is refused with its path")
{
  CHECK_THROWS_WITH(app::resolve_surface("ice", Json::parse(R"({ "confidence": 1.5 })"), "surfaces.ice"),
    ContainsSubstring("surfaces.ice.confidence"));
}

TEST_CASE("Every shipped terrain and surface file states its confidence")
{
  for (const auto* directory : { "terrains", "surfaces" }) {
    for (const auto& entry : std::filesystem::directory_iterator{ app::shipped_config_root() / directory }) {
      std::ifstream file{ entry.path() };
      const auto document = Json::parse(file, nullptr, true, true);
      INFO(entry.path().string());
      CHECK(document.contains("confidence"));
    }
  }
}

TEST_CASE("The settings read the area, resolution and costs of the traversability map")
{
  auto document = app::settings_to_document(
    app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} }));
  document["costmap"] = Json::parse(R"({ "min_x": -10, "max_y": 40, "resolution": 1.0,
    "lethal_confidence": 0.8, "ground": { "headings": 8, "weights": { "slope": 0.5 }, "risk": 0.7,
    "unknown": { "grip": 0.8 } } })");
  const auto settings = app::settings_from_document(document);

  CHECK(settings.costmap.planner.min_x == -10.0);
  CHECK(settings.costmap.planner.max_y == 40.0);
  CHECK(settings.costmap.planner.resolution == 1.0);
  CHECK(settings.costmap.planner.ground.risk == 0.7);
  CHECK(settings.costmap.planner.ground.unknown.grip == 0.8);
  CHECK(settings.costmap.planner.ground.unknown.drag == 1.0);
  CHECK(settings.costmap.planner.params.lethal_confidence == 0.8);
  CHECK(settings.costmap.planner.ground.headings == 8);
  CHECK(settings.costmap.planner.ground.weights.slope == 0.5);
  CHECK(settings.costmap.planner.ground.weights.grip == Approx(control::GroundCostWeights{}.grip));
}

TEST_CASE("The shipped settings state the traversability map")
{
  const auto document = app::settings_to_document(
    app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} }));
  std::ifstream file{ app::shipped_config_root() / "settings.json" };
  CHECK(Json::parse(file, nullptr, true, true).contains("costmap"));
  CHECK(document.at("costmap").contains("resolution"));
}

namespace {
auto shipped_document_with_zone_set(const std::string& zone_set) -> Json
{
  auto document = app::settings_to_document(
    app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} }));
  document["zone_sets"]["test"] = Json::parse(zone_set);
  document["zone_set"] = "test";
  return document;
}
}// namespace

TEST_CASE("The settings have no zones unless they name a zone set")
{
  const auto settings =
    app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  CHECK(app::active_zones(settings).empty());
}

TEST_CASE("The settings read the zones of the zone set that they name")
{
  const auto settings = app::settings_from_document(shipped_document_with_zone_set(
    R"({ "description": "a yard", "zones": [
      { "name": "yard", "kind": "keep_in", "boundary": [[0, 0], [50, 0], [50, 40], [0, 40]] },
      { "name": "pond", "kind": "keep_out", "boundary": [[10, 10], [20, 10], [15, 20]] } ] })"));

  const auto zones = app::active_zones(settings);
  REQUIRE(zones.size() == 2);
  CHECK(zones[0].kind == costmap::ZoneKind::keep_in);
  CHECK(zones[1].name == "pond");
  CHECK(zones[1].boundary[2].y == 20.0);
}

TEST_CASE("The settings refuse a zone whose boundary crosses itself, and name it")
{
  const auto document = shipped_document_with_zone_set(
    R"({ "zones": [ { "name": "bow", "kind": "keep_out", "boundary": [[0, 0], [2, 2], [2, 0], [0, 2]] } ] })");
  CHECK_THROWS_WITH(
    app::settings_from_document(document), ContainsSubstring("zone_sets.test.zones[0].boundary"));
}

TEST_CASE("The settings refuse a zone set that does not exist")
{
  auto document = shipped_document_with_zone_set(R"({ "zones": [] })");
  document["zone_set"] = "nowhere";
  CHECK_THROWS_AS(app::settings_from_document(document), config::ConfigError);
}

TEST_CASE("A configuration with zones reads back as it was written")
{
  const auto document = shipped_document_with_zone_set(
    R"({ "zones": [ { "name": "pond", "kind": "keep_out", "boundary": [[10, 10], [20, 10], [15, 20]] } ] })");
  const auto written = app::settings_to_document(app::settings_from_document(document));
  CHECK(app::settings_to_document(app::settings_from_document(written)) == written);
  CHECK(written["zone_sets"]["test"]["zones"][0]["kind"] == "keep_out");
}

TEST_CASE("The shipped settings use the perfect sensor set, which the truth provider gives")
{
  const auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  CHECK(settings.sensor_set == "perfect");
  CHECK(settings.visualizer_sensor_set == "rtk");
  CHECK(app::active_sensor_set(settings).ground_truth);
}

TEST_CASE("Each shipped sensor set but perfect states sensors with errors")
{
  const auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });

  for (const auto* name : { "rtk", "rtk_degraded", "low_cost" }) {
    const auto* preset = app::find_sensor_set(settings.sensor_sets, name);
    REQUIRE(preset != nullptr);
    CHECK_FALSE(preset->description.empty());
    CHECK_FALSE(preset->sensors.ground_truth);
    CHECK(preset->sensors.imu.timing.rate > 0.0);
    CHECK(preset->sensors.imu.angular_rate.white > 0.0);
    CHECK(preset->sensors.gnss.timing.rate > 0.0);
    CHECK(preset->sensors.compass.heading.white > 0.0);
  }
  CHECK(app::find_sensor_set(settings.sensor_sets, "rtk")->sensors.gnss.fix == control::GnssFix::rtk_fixed);
  CHECK(app::find_sensor_set(settings.sensor_sets, "rtk_degraded")->sensors.gnss.fix == control::GnssFix::rtk_float);
  CHECK(app::find_sensor_set(settings.sensor_sets, "low_cost")->sensors.gnss.fix == control::GnssFix::code_only);
}

TEST_CASE("The settings refuse a sensor set that does not exist")
{
  auto document = app::load_configuration_document({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  document["sensor_set"] = "lidar_only";
  CHECK_THROWS_WITH(app::settings_from_document(document), ContainsSubstring("lidar_only"));
}

TEST_CASE("A sensor set reads back as it was written")
{
  auto document = app::load_configuration_document({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  document["sensor_set"] = "rtk";
  const auto written = app::settings_to_document(app::settings_from_document(document));
  CHECK(app::settings_to_document(app::settings_from_document(written)) == written);
  CHECK(written["sensor_set"] == "rtk");
  CHECK(written["sensor_sets"]["rtk"]["gnss"]["fix"] == "rtk_fixed");
}

TEST_CASE("A chassis states the mount of the GNSS antenna")
{
  auto car = minimal_car();
  car["plant"]["chassis"] = Json::parse(R"({ "gnss_antenna": { "xyz": [1.5, 0.0, 1.9] } })");
  const Eigen::Vector3d antenna = car_setup(car).plant.chassis.gnss_antenna.translation();
  CHECK(antenna.x() == 1.5);
  CHECK(antenna.z() == 1.9);
}

TEST_CASE("Configuration: only the perfect sensor set senses the ground ahead, unless the settings say so",
  "[configuration][sensor_sets]")
{
  auto settings = shipped::settings();
  CHECK(app::senses_ground(settings));

  for (const auto* name : { "rtk", "rtk_degraded", "low_cost" }) {
    INFO(name);
    settings.sensor_set = name;
    CHECK_FALSE(app::senses_ground(settings));
  }

  settings.costmap.sensing.enabled = true;
  CHECK(app::senses_ground(settings));
  settings.sensor_set = "perfect";
  settings.costmap.sensing.enabled = false;
  CHECK_FALSE(app::senses_ground(settings));
}

TEST_CASE("Configuration: a sensor set can state that it senses the ground, and the written document keeps it",
  "[configuration][sensor_sets]")
{
  auto document = app::settings_to_document(shipped::settings());
  document["sensor_sets"]["rtk"]["senses_ground"] = true;
  document["sensor_set"] = "rtk";

  const auto settings = app::settings_from_document(document);

  CHECK(app::senses_ground(settings));
  CHECK(app::settings_to_document(settings)["sensor_sets"]["rtk"]["senses_ground"] == true);
}

TEST_CASE("A cell size of a local map that is not positive is refused with its path")
{
  auto document = minimal_car();
  document["local_map"]["resolution"] = 0.0;

  CHECK_THROWS_WITH(car_setup(document), ContainsSubstring("car.local_map.resolution"));
}
