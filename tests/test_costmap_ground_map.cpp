#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "costmap/ground_map.hpp"

using Catch::Approx;
using costmap::Estimate;
using costmap::GroundMap;
using costmap::GroundSample;

namespace {
auto east_slope(double grade, double confidence) -> costmap::GroundSource
{
  return [=](double, double) {
    return GroundSample{ .grade_east = Estimate{ .value = grade, .confidence = confidence },
      .grade_north = Estimate{ .value = 0.0, .confidence = confidence } };
  };
}

auto uniform_grip(double grip, double confidence) -> costmap::GroundSource
{
  return [=](double, double) { return GroundSample{ .grip = Estimate{ .value = grip, .confidence = confidence } }; };
}
}// namespace

TEST_CASE("GroundMap: with no source it knows nothing and gives neutral ground", "[costmap][ground_map]")
{
  const auto ground = GroundMap{}.at(3.0, 4.0);
  CHECK(ground.grade_east.confidence == 0.0);
  CHECK(ground.grip.confidence == 0.0);
  CHECK(ground.grade_east.value == 0.0);
  CHECK(ground.grade_north.value == 0.0);
  CHECK(ground.grip.value == 1.0);
  CHECK(ground.drag.value == 1.0);
}

TEST_CASE("GroundMap: each property fuses only the sources that give it", "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("terrain", east_slope(0.2, 0.6));
  map.set_source("surface", uniform_grip(0.5, 0.6));
  const auto ground = map.at(0.0, 0.0);
  CHECK(ground.grade_east.value == Approx(0.2));
  CHECK(ground.grade_east.confidence == Approx(0.6));
  CHECK(ground.grip.value == Approx(0.5));
  CHECK(ground.grip.confidence == Approx(0.6));
  CHECK(ground.drag.confidence == 0.0);
}

TEST_CASE("GroundMap: sources of one property fuse by confidence", "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("surface", uniform_grip(1.0, 0.2));
  map.set_source("learned", uniform_grip(0.3, 0.9));
  const auto grip = map.at(0.0, 0.0).grip;
  CHECK(grip.value < 0.35);
  CHECK(grip.confidence == Approx(0.92));
}

TEST_CASE("GroundMap: a source set again under its name replaces the old one", "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("surface", uniform_grip(1.0, 0.6));
  map.set_source("surface", uniform_grip(0.4, 0.6));
  CHECK(map.at(0.0, 0.0).grip.value == Approx(0.4));
}

TEST_CASE("GroundMap: a removed source no longer counts", "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("surface", uniform_grip(0.4, 0.6));
  map.remove_source("surface");
  CHECK(map.at(0.0, 0.0).grip.confidence == 0.0);
}

namespace {
auto uniform_surface(double grip, double drag, double confidence) -> costmap::GroundSource
{
  return [=](double, double) {
    return GroundSample{ .grip = Estimate{ .value = grip, .confidence = confidence },
      .drag = Estimate{ .value = drag, .confidence = confidence } };
  };
}
}// namespace

TEST_CASE("GroundMap: worse learned ground does not count for what can be passed", "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("surface", uniform_surface(0.8, 1.5, 0.6));
  map.set_source("learned", uniform_surface(0.1, 6.0, 0.95), costmap::GroundSourceKind::learned);

  const auto ground = map.for_passability(0.0, 0.0);

  CHECK(ground.grip.value == Approx(0.8));
  CHECK(ground.drag.value == Approx(1.5));
  CHECK(ground.grip.confidence == Approx(0.6));
  CHECK(map.at(0.0, 0.0).grip.value < 0.2);
}

TEST_CASE("GroundMap: better learned ground counts for what can be passed", "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("surface", uniform_surface(0.1, 6.0, 0.6));
  map.set_source("learned", uniform_surface(0.9, 1.0, 0.95), costmap::GroundSourceKind::learned);

  const auto ground = map.for_passability(0.0, 0.0);

  CHECK(ground.grip.value == Approx(map.at(0.0, 0.0).grip.value));
  CHECK(ground.drag.value == Approx(map.at(0.0, 0.0).drag.value));
}

TEST_CASE("GroundMap: sensed ground replaces what the map states, for each property that it gives", "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("prior", uniform_surface(1.0, 1.5, 0.6));
  map.set_source("sensed", uniform_grip(0.1, 0.6), costmap::GroundSourceKind::sensed);

  const auto ground = map.at(0.0, 0.0);

  CHECK(ground.grip.value == Approx(0.1));
  CHECK(ground.grip.confidence == Approx(0.6));
  CHECK(ground.drag.value == Approx(1.5));
}

TEST_CASE("GroundMap: ground sensed without confidence does not replace what the map states", "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("prior", uniform_grip(0.8, 0.6));
  map.set_source("sensed", uniform_grip(0.1, 0.0), costmap::GroundSourceKind::sensed);

  CHECK(map.at(0.0, 0.0).grip.value == Approx(0.8));
}

TEST_CASE("GroundMap: learned ground fuses with sensed ground", "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("sensed", uniform_grip(0.8, 0.5), costmap::GroundSourceKind::sensed);
  map.set_source("learned", uniform_grip(0.2, 0.5), costmap::GroundSourceKind::learned);

  CHECK(map.at(0.0, 0.0).grip.value == Approx(0.5));
  CHECK(map.without_learned(0.0, 0.0).grip.value == Approx(0.8));
}

TEST_CASE("GroundMap: the ground that the vehicle found has only the properties that it sensed or learned",
  "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("prior", uniform_surface(0.9, 1.5, 0.6));
  map.set_source("sensed", uniform_grip(0.1, 0.6), costmap::GroundSourceKind::sensed);

  const auto found = map.found_at(0.0, 0.0);

  REQUIRE(found.sensed.grip.has_value());
  CHECK(found.sensed.grip->value == Approx(0.1));
  CHECK_FALSE(found.sensed.drag.has_value());
  CHECK_FALSE(found.sensed.grade_east.has_value());
  CHECK(found.with_learned == GroundSample{});
}

TEST_CASE("GroundMap: ground that the vehicle learned a little counts together with what the map states",
  "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("prior", uniform_grip(1.0, 0.6));
  map.set_source("learned", uniform_grip(0.2, 0.1), costmap::GroundSourceKind::learned);

  const auto found = map.found_at(0.0, 0.0);

  REQUIRE(found.with_learned.grip.has_value());
  CHECK(*found.with_learned.grip == map.at(0.0, 0.0).grip);
  CHECK(found.with_learned.grip->value > 0.8);
  CHECK(found.sensed == GroundSample{});
}

TEST_CASE("GroundMap: the vehicle found nothing where only a map states the ground", "[costmap][ground_map]")
{
  GroundMap map;
  map.set_source("prior", uniform_surface(0.9, 1.5, 0.6));
  map.set_source("learned", uniform_grip(0.2, 0.0), costmap::GroundSourceKind::learned);

  CHECK(map.found_at(0.0, 0.0) == costmap::FoundSample{});
}
