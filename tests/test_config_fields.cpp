#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <cmath>
#include <limits>
#include <numbers>

#include "config/control_fields.hpp"
#include "config/document.hpp"
#include "config/fields.hpp"

using Catch::Matchers::ContainsSubstring;
using config::ConfigError;
using config::Json;

TEST_CASE("Reading a struct changes only the fields that the document states")
{
  control::MpcConfig mpc;
  mpc.horizon_steps = 12;
  config::read_onto(Json::parse(R"({ "weights": { "turn_rate": 6.0 } })"), mpc);

  CHECK(mpc.weights.turn_rate == 6.0);
  CHECK(mpc.horizon_steps == 12);
  CHECK(mpc.weights.lateral == control::MpcWeights{}.lateral);
}

TEST_CASE("Writing a struct and reading it back gives the same document")
{
  control::MpcConfig mpc;
  mpc.axle_grip = control::AxleGripLayout{};
  mpc.weights.speed = 6.0;
  const Json written = config::to_json(mpc);

  control::MpcConfig read_back;
  config::read_onto(written, read_back);

  CHECK(config::to_json(read_back) == written);
}

TEST_CASE("An unknown key is refused with its full path")
{
  control::MpcConfig mpc;
  CHECK_THROWS_WITH(config::read_onto(Json::parse(R"({ "weights": { "turn_rat": 6.0 } })"), mpc, "mpc"),
    ContainsSubstring("mpc.weights.turn_rat") and ContainsSubstring("unknown key"));
}

TEST_CASE("A value of the wrong type is refused with its full path")
{
  control::MpcConfig mpc;
  CHECK_THROWS_WITH(config::read_onto(Json::parse(R"({ "solver": { "max_iterations": "many" } })"), mpc, "mpc"),
    ContainsSubstring("mpc.solver.max_iterations"));
  CHECK_THROWS_AS(config::read_onto(Json::parse(R"({ "horizon_steps": 2.5 })"), mpc), ConfigError);
  CHECK_THROWS_AS(config::read_onto(Json::parse(R"({ "weights": 4 })"), mpc), ConfigError);
}

TEST_CASE("An infinite value is written as inf and read back")
{
  control::GripEstimatorParams grip;
  const Json written = config::to_json(grip);
  CHECK(written.at("nominal") == "inf");

  grip.nominal = 3.0;
  config::read_onto(written, grip);
  CHECK(std::isinf(grip.nominal));
}

TEST_CASE("An empty optional is written as null, and null empties it")
{
  control::MpcConfig mpc;
  CHECK(config::to_json(mpc).at("axle_grip").is_null());

  config::read_onto(Json::parse(R"({ "axle_grip": { "mass": 12.0 } })"), mpc);
  REQUIRE(mpc.axle_grip.has_value());
  CHECK(mpc.axle_grip->mass == 12.0);
  CHECK(mpc.axle_grip->front_brake_share == control::AxleGripLayout{}.front_brake_share);

  config::read_onto(Json::parse(R"({ "axle_grip": null })"), mpc);
  CHECK_FALSE(mpc.axle_grip.has_value());
}

TEST_CASE("An enum is written by name, and an unknown name is refused")
{
  control::Drivetrain drivetrain;
  drivetrain.center_differential = control::Differential::limited_slip;
  CHECK(config::to_json(drivetrain).at("center_differential") == "limited_slip");

  CHECK_THROWS_WITH(config::read_onto(Json::parse(R"({ "driven_axles": "middle" })"), drivetrain, "drivetrain"),
    ContainsSubstring("drivetrain.driven_axles") and ContainsSubstring("front, rear, all"));
}

TEST_CASE("A pose is written as a position and roll, pitch and yaw")
{
  control::Chassis chassis;
  config::read_onto(Json::parse(R"({ "imu": { "xyz": [0.28, 0.0, 0.30], "rpy": [0.0, 0.0, 1.5707963267948966] } })"),
    chassis);

  CHECK(chassis.imu.translation().isApprox(Eigen::Vector3d{ 0.28, 0.0, 0.30 }));
  const Eigen::Vector3d x_axis = chassis.imu.linear() * Eigen::Vector3d::UnitX();
  CHECK(x_axis.isApprox(Eigen::Vector3d::UnitY()));

  const Json written = config::to_json(chassis).at("imu");
  CHECK(written.at("rpy")[2].get<double>() == Catch::Approx(std::numbers::pi / 2));
}

TEST_CASE("A pose with no rotation is written without rpy")
{
  const Json written = config::to_json(control::Chassis{}).at("center_of_mass");
  CHECK(written.contains("xyz"));
  CHECK_FALSE(written.contains("rpy"));
}

TEST_CASE("An inertia is written as its diagonal, and read from a full matrix")
{
  control::Chassis chassis;
  CHECK(config::to_json(chassis).at("inertia").at("diagonal") == Json::array({ 550.0, 2'300.0, 2'500.0 }));

  config::read_onto(Json::parse(R"({ "inertia": { "matrix": [[1, 0.5, 0], [0.5, 2, 0], [0, 0, 3]] } })"), chassis);
  CHECK(chassis.inertia(0, 1) == 0.5);
  CHECK(config::to_json(chassis).at("inertia").contains("matrix"));
}

TEST_CASE("A list is replaced as a whole")
{
  control::SurfaceField surface;
  surface.patches = { {}, {}, {} };
  config::read_onto(Json::parse(R"({ "patches": [ { "x": 5, "grip": 0.2 } ] })"), surface);

  REQUIRE(surface.patches.size() == 1);
  CHECK(surface.patches[0].x == 5.0);
  CHECK(surface.patches[0].radius == control::SurfacePatch{}.radius);
}

TEST_CASE("A strip of a surface has a line of points as [x, y]")
{
  control::SurfaceField surface;
  config::read_onto(
    Json::parse(R"({ "strips": [ { "points": [[1, 2], [3, 4]], "width": 1.5, "edge": 0.2, "grip": 0.4, "drag": 5 } ] })"),
    surface);

  REQUIRE(surface.strips.size() == 1);
  const control::SurfaceStrip stream{
    .points = { { 1.0, 2.0 }, { 3.0, 4.0 } }, .width = 1.5, .edge = 0.2, .grip = 0.4, .drag = 5.0
  };
  CHECK(surface.strips[0] == stream);
}

TEST_CASE("An unknown key in a list element is refused with its index")
{
  control::SurfaceField surface;
  CHECK_THROWS_WITH(config::read_onto(Json::parse(R"({ "patches": [ {}, { "slick": 1 } ] })"), surface, "surface"),
    ContainsSubstring("surface.patches[1].slick"));
}

TEST_CASE("A document may hold comments")
{
  const Json document = config::parse_document(R"({
    // a line comment
    "a": 1, /* a block comment */ "b": 2
  })",
    "inline");
  CHECK(document.at("b") == 2);
}

TEST_CASE("A document that does not parse is refused with its source name")
{
  CHECK_THROWS_WITH(config::parse_document(R"({ "a": })", "vehicles/broken.json"),
    ContainsSubstring("vehicles/broken.json"));
}

TEST_CASE("Merging replaces values and lists, and merges objects")
{
  Json base = Json::parse(R"({ "a": { "b": 1, "c": 2 }, "list": [1, 2, 3], "kept": true })");
  config::merge(base, Json::parse(R"({ "a": { "c": 5 }, "list": [9], "added": null })"));

  CHECK(base == Json::parse(R"({ "a": { "b": 1, "c": 5 }, "list": [9], "kept": true, "added": null })"));
}

TEST_CASE("An assignment sets one value at a dotted path")
{
  CHECK(config::assignment_patch("vehicles.x_maxx.plant.body.mass=13.5")
        == Json::parse(R"({ "vehicles": { "x_maxx": { "plant": { "body": { "mass": 13.5 } } } } })"));
}

TEST_CASE("An assignment value that is not JSON is a string")
{
  CHECK(config::assignment_patch("terrain=ridge") == Json::parse(R"({ "terrain": "ridge" })"));
  CHECK(config::assignment_patch("drive.kind=\"guided\"") == Json::parse(R"({ "drive": { "kind": "guided" } })"));
}

TEST_CASE("An assignment without a path or a value is refused")
{
  CHECK_THROWS_AS(config::assignment_patch("mass"), ConfigError);
  CHECK_THROWS_AS(config::assignment_patch("=3"), ConfigError);
  CHECK_THROWS_AS(config::assignment_patch("a..b=3"), ConfigError);
}

TEST_CASE("Every control-side structure round-trips through its document")
{
  control::SpeedProfileParams profile;
  profile.turning_radius = 3.0;
  control::GuidanceParams guidance;
  guidance.impasse.slide_growth = 0.25;
  control::SkidSteerModel skid_steer;
  skid_steer.max_yaw_acceleration = 2.0;
  control::Terrain terrain;
  terrain.hills = { { .x = 1, .y = 2, .height = 3, .radius = 4 } };
  control::MpcConfig mpc;
  mpc.axle_grip = control::AxleGripLayout{};
  control::GroundEstimatorConfig ground_estimator;
  ground_estimator.side_grip = control::SideGripLayout{};
  ground_estimator.turn_response.time_constant = 1.0;

  const auto round_trips = [](const auto& value) {
    auto read_back = std::remove_cvref_t<decltype(value)>{};
    config::read_onto(config::to_json(value), read_back);
    return config::to_json(read_back) == config::to_json(value);
  };
  CHECK(round_trips(profile));
  CHECK(round_trips(guidance));
  CHECK(round_trips(skid_steer));
  CHECK(round_trips(control::AckermannModel{}));
  CHECK(round_trips(terrain));
  CHECK(round_trips(mpc));
  CHECK(round_trips(ground_estimator));
  CHECK(round_trips(control::SideSpeedDriveParams{ .slip_lead = 0.5 }));
}

TEST_CASE("An outline is read as a list of points in base_link and written the same way")
{
  control::Chassis chassis;
  config::read_onto(Json::parse(R"({ "outline": [[-1.0, -0.9], [4.0, -0.9], [4.0, 0.9], [-1.0, 0.9]] })"), chassis);

  REQUIRE(chassis.outline.size() == 4);
  CHECK(chassis.outline[1].isApprox(Eigen::Vector2d{ 4.0, -0.9 }));
  CHECK(config::to_json(chassis).at("outline")[3] == Json::array({ -1.0, 0.9 }));
}

TEST_CASE("An outline point that is not two numbers is refused with its path")
{
  control::Chassis chassis;
  CHECK_THROWS_WITH(config::read_onto(Json::parse(R"({ "outline": [[1.0, 2.0, 3.0]] })"), chassis, "chassis"),
    ContainsSubstring("chassis.outline[0]") and ContainsSubstring("2 numbers"));
}

TEST_CASE("A terrain reads its escarpments")
{
  control::Terrain terrain;
  config::read_onto(Json::parse(R"({ "escarpments": [
    { "from_x": 70, "from_y": -25, "to_x": 20, "to_y": -25, "height": 4, "wall": 1.5, "ramp": 25 } ] })"),
    terrain);

  REQUIRE(terrain.escarpments.size() == 1);
  CHECK(terrain.escarpments[0].to_x == 20.0);
  CHECK(terrain.escarpments[0].wall == 1.5);
  CHECK(config::to_json(terrain).at("escarpments")[0].at("ramp") == 25.0);
}
