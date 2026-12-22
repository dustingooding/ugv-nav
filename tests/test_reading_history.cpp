#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/reading_history.hpp"

using Catch::Approx;

TEST_CASE("A reading history with no readings gives no reading", "[reading_history]")
{
  const control::ReadingHistory history{ 1.0 };

  CHECK_FALSE(history.at(0.0).has_value());
}

TEST_CASE("A reading history gives the newest reading at or after its time", "[reading_history]")
{
  control::ReadingHistory history{ 1.0 };
  history.add({ .value = 1.0, .standard_deviation = 0.1, .measured_at = 0.0 });
  history.add({ .value = 2.0, .standard_deviation = 0.2, .measured_at = 0.1 });

  const auto reading = history.at(0.3);

  REQUIRE(reading.has_value());
  CHECK(reading->value == 2.0);
  CHECK(reading->standard_deviation == 0.2);
  CHECK(reading->measured_at == 0.1);
}

TEST_CASE("A reading history interpolates between the readings around a time", "[reading_history]")
{
  control::ReadingHistory history{ 1.0 };
  history.add({ .value = 1.0, .standard_deviation = 0.1, .measured_at = 0.0 });
  history.add({ .value = 3.0, .standard_deviation = 0.3, .measured_at = 0.2 });

  const auto reading = history.at(0.05);

  REQUIRE(reading.has_value());
  CHECK(reading->value == Approx(1.5));
  CHECK(reading->standard_deviation == Approx(0.3));
  CHECK(reading->measured_at == Approx(0.05));
}

TEST_CASE("A reading history gives no reading before the oldest that it keeps", "[reading_history]")
{
  control::ReadingHistory history{ 0.5 };
  for (int step = 0; step <= 10; ++step) {
    history.add({ .value = static_cast<double>(step), .measured_at = 0.1 * step });
  }

  CHECK_FALSE(history.at(0.4).has_value());
  REQUIRE(history.at(0.5).has_value());
  CHECK(history.at(0.5)->value == Approx(5.0));
}

TEST_CASE("A reading history replaces a reading of the same time", "[reading_history]")
{
  control::ReadingHistory history{ 1.0 };
  history.add({ .value = 1.0, .measured_at = 0.0 });
  history.add({ .value = 2.0, .measured_at = 0.0 });

  CHECK(history.at(0.0)->value == 2.0);
}

TEST_CASE("A reading history starts again from a reading older than its newest", "[reading_history]")
{
  control::ReadingHistory history{ 1.0 };
  history.add({ .value = 1.0, .measured_at = 5.0 });
  history.add({ .value = 2.0, .measured_at = 1.0 });

  CHECK(history.at(5.0)->value == 2.0);
}

TEST_CASE("A reading history forgets its readings on reset", "[reading_history]")
{
  control::ReadingHistory history{ 1.0 };
  history.add({ .value = 1.0, .measured_at = 0.0 });

  history.reset();

  CHECK_FALSE(history.at(0.0).has_value());
}
