#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>

#include "assured/bounded_value.hpp"

using assured::bounded_value;

namespace {
using Limits = std::numeric_limits<double>;
constexpr double not_a_number{ Limits::quiet_NaN() };
constexpr double infinity{ Limits::infinity() };

// The limits of a speed command: 2 m/s backward, 8 m/s forward.
constexpr double lower{ -2.0 };
constexpr double upper{ 8.0 };
}// namespace

TEST_CASE("A value within the limits passes unchanged", "[assured]")
{
  CHECK(bounded_value(3.7, lower, upper) == 3.7);
  CHECK(bounded_value(-0.1, lower, upper) == -0.1);
  CHECK(bounded_value(lower, lower, upper) == lower);
  CHECK(bounded_value(upper, lower, upper) == upper);
  CHECK(bounded_value(Limits::denorm_min(), lower, upper) == Limits::denorm_min());
}

TEST_CASE("A value outside the limits becomes the nearest limit", "[assured]")
{
  CHECK(bounded_value(std::nextafter(upper, infinity), lower, upper) == upper);
  CHECK(bounded_value(std::nextafter(lower, -infinity), lower, upper) == lower);
  CHECK(bounded_value(Limits::max(), lower, upper) == upper);
  CHECK(bounded_value(Limits::lowest(), lower, upper) == lower);
}

TEST_CASE("A value that is not finite becomes zero", "[assured]")
{
  CHECK(bounded_value(not_a_number, lower, upper) == 0.0);
  CHECK(bounded_value(-not_a_number, lower, upper) == 0.0);
  CHECK(bounded_value(Limits::signaling_NaN(), lower, upper) == 0.0);
  CHECK(bounded_value(infinity, lower, upper) == 0.0);
  CHECK(bounded_value(-infinity, lower, upper) == 0.0);
}

TEST_CASE("Limits that are not usable give zero", "[assured]")
{
  CHECK(bounded_value(3.0, not_a_number, upper) == 0.0);
  CHECK(bounded_value(3.0, lower, not_a_number) == 0.0);
  CHECK(bounded_value(3.0, lower, infinity) == 0.0);
  CHECK(bounded_value(3.0, -infinity, upper) == 0.0);
  CHECK(bounded_value(3.0, upper, lower) == 0.0);
  CHECK(bounded_value(3.0, 1.0, upper) == 0.0);
}
