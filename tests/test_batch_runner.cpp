#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <sstream>
#include <string>
#include <vector>

#include "app/batch_runner.hpp"
#include "app/configuration.hpp"

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using config::ConfigError;
using config::Json;

namespace {
auto shipped_document() -> const Json&
{
  static const auto document =
    app::load_configuration_document({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  return document;
}

struct Outcome
{
  bool all_ran{};
  std::string text;
  std::vector<Json> lines;
};

auto run(const std::string& batch, int jobs = 1) -> Outcome
{
  std::ostringstream results;
  Outcome outcome;
  outcome.all_ran = app::run_batch(shipped_document(), app::parse_batch(Json::parse(batch)), jobs, results);
  outcome.text = results.str();
  std::istringstream lines{ outcome.text };
  for (std::string line; std::getline(lines, line);) { outcome.lines.push_back(Json::parse(line)); }
  return outcome;
}
}// namespace

TEST_CASE("A batch run takes its options and its configuration values from the batch", "[batch]")
{
  const auto outcome = run(R"([{ "name": "slick", "scenario": "slalom", "duration": 2,
    "set": { "vehicle": "x_maxx", "surface": "ice", "vehicles.x_maxx.drive.kind": "guided", "simulation.seed": 11 } }])");

  CHECK(outcome.all_ran);
  REQUIRE(outcome.lines.size() == 1);
  const auto& line = outcome.lines.front();
  CHECK(line["run"] == 0);
  CHECK(line["name"] == "slick");
  CHECK(line["vehicle"] == "x_maxx_guided");
  CHECK(line["scenario"] == "slalom");
  CHECK(line["surface"] == "ice");
  CHECK(line["seed"] == 11);
  CHECK(line["simulated_s"].get<double>() == Approx(2.0).margin(0.06));
  CHECK(line["result"] == "FAIL");
  CHECK(line["first_lap_s"].is_null());
}

TEST_CASE("A batch run gives the result of the same run alone", "[batch]")
{
  const auto outcome = run(R"([{ "scenario": "circuit", "duration": 5, "set": { "terrain": "rolling_hills" } }])");

  const auto settings = app::load_settings(
    { .root = app::shipped_config_root(), .overlays = {}, .assignments = { "terrain=rolling_hills" } });
  std::ostringstream report;
  const auto alone = app::run_headless(settings, { .scenario = "circuit", .duration = 5.0 }, report);

  REQUIRE(outcome.lines.size() == 1);
  CHECK(outcome.lines.front()["max_lateral_m"].get<double>() == alone.max_lateral);
  CHECK(outcome.lines.front()["rms_lateral_m"].get<double>() == alone.rms_lateral);
  CHECK(outcome.lines.front()["max_speed_error_mps"].get<double>() == alone.max_speed_error);
  CHECK_THAT(report.str(), ContainsSubstring("simulated 5.0 s -> FAIL"));
}

TEST_CASE("A plant value of a batch run reaches the values derived from it", "[batch]")
{
  // The planner knows the lower grip, and judges the side slope with it.
  const auto outcome = run(R"([
    { "duration": 0.1, "set": { "terrain": "incline" } },
    { "duration": 0.1, "set": { "terrain": "incline", "vehicles.f150.plant.body.traction_coefficient": 0.03 } }])");

  REQUIRE(outcome.lines.size() == 2);
  CHECK(outcome.lines[0]["route_traversable"] == true);
  CHECK(outcome.lines[1]["route_traversable"] == false);
}

TEST_CASE("The results of a batch do not depend on the number of jobs, and keep its order", "[batch]")
{
  const std::string batch = R"([
    { "duration": 6, "set": { "sensor_set": "rtk", "simulation.seed": 1 } },
    { "duration": 1, "set": { "sensor_set": "rtk", "simulation.seed": 2 } },
    { "duration": 4, "set": { "vehicle": "warthog", "surface": "ice_patches" } },
    { "duration": 1, "set": { "vehicle": "x_maxx" } },
    { "duration": 3, "heading": 90, "speed": 3 },
    { "duration": 6, "set": { "sensor_set": "rtk", "simulation.seed": 3 } }])";

  const auto in_turn = run(batch, 1);
  const auto together = run(batch, 6);

  CHECK(in_turn.text == together.text);
  REQUIRE(together.lines.size() == 6);
  for (std::size_t index = 0; index < 6; ++index) { CHECK(together.lines[index]["run"] == index); }
  CHECK(together.lines[0]["rms_lateral_m"] != together.lines[5]["rms_lateral_m"]);
}

TEST_CASE("A batch run that cannot start gives its error, and the others go on", "[batch]")
{
  const auto outcome = run(R"([
    { "name": "typo", "set": { "vehicles.f150.mpc.grip_margn": 0.8 } },
    { "name": "lost", "scenario": "nowhere" },
    { "duration": 1 }])");

  CHECK_FALSE(outcome.all_ran);
  REQUIRE(outcome.lines.size() == 3);
  CHECK(outcome.lines[0]["name"] == "typo");
  CHECK_THAT(outcome.lines[0]["error"].get<std::string>(), ContainsSubstring("grip_margn: unknown key"));
  CHECK_THAT(outcome.lines[1]["error"].get<std::string>(), ContainsSubstring("unknown scenario 'nowhere'"));
  CHECK_FALSE(outcome.lines[2].contains("error"));
}

TEST_CASE("A batch document with a wrong member is refused with its path", "[batch]")
{
  CHECK_THROWS_AS(app::parse_batch(Json::parse(R"({ "duration": 1 })")), ConfigError);
  CHECK_THROWS_WITH(app::parse_batch(Json::parse(R"([{}, { "scenaro": "slalom" }])")), ContainsSubstring("batch[1].scenaro"));
  CHECK_THROWS_WITH(app::parse_batch(Json::parse(R"([{ "duration": 0 }])")), ContainsSubstring("batch[0].duration"));
  CHECK_THROWS_WITH(app::parse_batch(Json::parse(R"([{ "laps": -1 }])")), ContainsSubstring("batch[0].laps"));
}

TEST_CASE("A batch run counts the results of the check of the QP solutions", "[batch]")
{
  const auto outcome = run(R"([{ "duration": 2 }, { "duration": 2, "set": { "vehicles.f150.mpc.qp_check.enabled": false } }])");

  CHECK(outcome.all_ran);
  REQUIRE(outcome.lines.size() == 2);
  const auto& check = outcome.lines[0]["qp_check"];
  CHECK(check["checked"] == check["by_status"]["solved"]["accepted"]);
  CHECK(check["checked"].get<int>() >= 40);
  CHECK(check["rejected"] == 0);
  CHECK(check["longest_rejected_run"] == 0);
  CHECK(check["solved_largest_move"].get<double>() < 1e-5);
  CHECK(check["solved_largest_distance"].get<double>() < 1e-6);
  CHECK(outcome.lines[1]["qp_check"].is_null());
}

TEST_CASE("A batch run counts each rejected solution as a solver failure, and stops the vehicle", "[batch]")
{
  const auto outcome =
    run(R"([{ "duration": 2, "set": { "vehicles.f150.mpc.qp_check.move": 0, "vehicles.f150.mpc.qp_check.distance": 0 } }])");

  REQUIRE(outcome.lines.size() == 1);
  const auto& result = outcome.lines[0];
  CHECK(result["qp_check"]["rejected"].get<int>() > 0);
  CHECK(result["solver_failures"] == result["qp_check"]["rejected"]);
  CHECK(result["emergency_stopped"] == true);
}
