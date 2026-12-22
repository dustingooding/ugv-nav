#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <optional>

#include "control/ground_recorder.hpp"

using Catch::Approx;
using control::GripReading;
using control::GroundRecorder;
using control::ResistanceReading;
using costmap::GroundProperty;

namespace {
constexpr control::GroundRecorderParams test_params{
  .stretch = 0.5, .position_tolerance = 0.05, .nominal_grip = 8.0, .rolling_load = 0.15, .jump = 5.0
};

auto at(double x) -> costmap::Pose { return { .x = x, .y = 0.0, .yaw = 0.0 }; }

// [m] The standard deviation of the position that an exact estimate states.
constexpr double no_deviation{ 0.0 };

auto slide(double grip, double tolerance) -> std::optional<GripReading>
{
  return GripReading{ .value = grip, .tolerance = tolerance, .least = false };
}

auto delivered(double grip) -> std::optional<GripReading>
{
  return GripReading{ .value = grip, .tolerance = 0.1, .least = true };
}

auto of_property(const std::vector<costmap::GroundReading>& readings, GroundProperty property, bool least)
  -> std::vector<costmap::GroundReading>
{
  std::vector<costmap::GroundReading> found;
  for (const auto& reading : readings) {
    if (reading.property == property and reading.least == least) { found.push_back(reading); }
  }
  return found;
}
}// namespace

TEST_CASE("GroundRecorder: gives no reading before a stretch is driven", "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), no_deviation, slide(2.0, 0.1), std::nullopt);
  recorder.observe(at(0.3), no_deviation, slide(2.0, 0.1), std::nullopt);
  CHECK(recorder.take().empty());
}

TEST_CASE("GroundRecorder: a stretch gives its grip as a multiplier of the vehicle's grip", "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), no_deviation, slide(2.0, 0.4), std::nullopt);
  recorder.observe(at(0.6), no_deviation, std::nullopt, std::nullopt);
  const auto readings = recorder.take();
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].property == GroundProperty::grip);
  CHECK(readings[0].value == Approx(0.25));
  CHECK(readings[0].tolerance == Approx(0.05));
  CHECK(readings[0].position_tolerance == Approx(0.05));
  CHECK_FALSE(readings[0].least);
  CHECK(readings[0].pose.x == Approx(0.0));
}

TEST_CASE("GroundRecorder: the least uncertain measurement of a stretch counts, at its pose", "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), no_deviation, slide(2.0, 0.4), std::nullopt);
  recorder.observe(at(0.2), no_deviation, slide(1.6, 0.1), std::nullopt);
  recorder.observe(at(0.4), no_deviation, slide(2.4, 0.3), std::nullopt);
  recorder.observe(at(0.6), no_deviation, std::nullopt, std::nullopt);
  const auto readings = of_property(recorder.take(), GroundProperty::grip, false);
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].value == Approx(0.2));
  CHECK(readings[0].pose.x == Approx(0.2));
}

TEST_CASE("GroundRecorder: the highest least grip of a stretch counts", "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), no_deviation, delivered(2.0), std::nullopt);
  recorder.observe(at(0.2), no_deviation, delivered(4.0), std::nullopt);
  recorder.observe(at(0.4), no_deviation, delivered(3.0), std::nullopt);
  recorder.observe(at(0.6), no_deviation, std::nullopt, std::nullopt);
  const auto readings = of_property(recorder.take(), GroundProperty::grip, true);
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].value == Approx(0.5));
}

TEST_CASE("GroundRecorder: a road load reads as a drag multiplier of the vehicle's rolling load", "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), no_deviation, std::nullopt, ResistanceReading{ .value = 0.3, .tolerance = 0.075 });
  recorder.observe(at(0.6), no_deviation, std::nullopt, std::nullopt);
  const auto readings = recorder.take();
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].property == GroundProperty::drag);
  CHECK(readings[0].value == Approx(3.0));
  CHECK(readings[0].tolerance == Approx(0.5));
}

TEST_CASE("GroundRecorder: a load below the model reads as less drag, never below none", "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), no_deviation, std::nullopt, ResistanceReading{ .value = -0.3, .tolerance = 0.075 });
  recorder.observe(at(0.6), no_deviation, std::nullopt, std::nullopt);
  CHECK(recorder.take()[0].value == Approx(0.0));
}

TEST_CASE("GroundRecorder: with no rolling load it gives no drag reading", "[ground_recorder]")
{
  auto params = test_params;
  params.rolling_load = 0.0;
  GroundRecorder recorder{ params };
  recorder.observe(at(0.0), no_deviation, std::nullopt, ResistanceReading{ .value = 0.3, .tolerance = 0.075 });
  recorder.observe(at(0.6), no_deviation, std::nullopt, std::nullopt);
  CHECK(recorder.take().empty());
}

TEST_CASE("GroundRecorder: consecutive stretches have consecutive numbers", "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), no_deviation, slide(2.0, 0.1), std::nullopt);
  recorder.observe(at(0.6), no_deviation, slide(2.0, 0.1), std::nullopt);
  recorder.observe(at(1.2), no_deviation, std::nullopt, std::nullopt);
  const auto readings = recorder.take();
  REQUIRE(readings.size() == 2);
  CHECK(readings[1].sequence == readings[0].sequence + 1);
  CHECK(recorder.take().empty());
}

TEST_CASE("GroundRecorder: a jump of the position starts a new pass", "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), no_deviation, slide(2.0, 0.1), std::nullopt);
  recorder.observe(at(0.6), no_deviation, slide(2.0, 0.1), std::nullopt);
  recorder.observe(at(20.0), no_deviation, slide(2.0, 0.1), std::nullopt);
  recorder.observe(at(20.6), no_deviation, std::nullopt, std::nullopt);
  const auto readings = recorder.take();
  REQUIRE(readings.size() == 2);
  CHECK(readings[0].pose.x == Approx(0.0));
  CHECK(readings[1].pose.x == Approx(20.0));
  CHECK(readings[1].sequence > readings[0].sequence + 1);
}

TEST_CASE("GroundRecorder: a reset drops the stretch and starts a new pass", "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), no_deviation, slide(2.0, 0.1), std::nullopt);
  recorder.observe(at(0.6), no_deviation, std::nullopt, std::nullopt);
  const auto first = recorder.take();
  recorder.observe(at(0.7), no_deviation, slide(2.0, 0.1), std::nullopt);
  recorder.reset();
  recorder.observe(at(0.8), no_deviation, slide(2.0, 0.1), std::nullopt);
  recorder.observe(at(1.4), no_deviation, std::nullopt, std::nullopt);
  const auto second = recorder.take();
  REQUIRE(second.size() == 1);
  CHECK(second[0].pose.x == Approx(0.8));
  CHECK(second[0].sequence > first[0].sequence + 1);
}

TEST_CASE("GroundRecorder: a reading states the position deviation of the estimate when it is larger than the floor",
  "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), 0.3, slide(2.0, 0.4), std::nullopt);
  recorder.observe(at(0.6), 0.3, std::nullopt, std::nullopt);
  const auto readings = recorder.take();
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].position_tolerance == Approx(0.3));
}

TEST_CASE("GroundRecorder: a reading states at least the declared position tolerance", "[ground_recorder]")
{
  GroundRecorder recorder{ test_params };
  recorder.observe(at(0.0), 0.01, slide(2.0, 0.4), std::nullopt);
  recorder.observe(at(0.6), 0.01, std::nullopt, std::nullopt);
  const auto readings = recorder.take();
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].position_tolerance == Approx(0.05));
}
