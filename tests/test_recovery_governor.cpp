#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/recovery_governor.hpp"

using Catch::Approx;

namespace {
auto governor() -> control::RecoveryGovernor
{
  return control::RecoveryGovernor{ { .deadband = 1.0, .distance = 4.0, .speed_floor = 0.15 } };
}
}// namespace

TEST_CASE("Recovery governor keeps the full speed within the deadband", "[recovery]")
{
  auto recovery = governor();

  CHECK(recovery.govern(0.8) == Approx(1.0));
  CHECK_FALSE(recovery.at_floor());
}

TEST_CASE("Recovery governor decreases the speed as the cross-track error increases past the deadband", "[recovery]")
{
  auto recovery = governor();

  CHECK(recovery.govern(3.0) == Approx(1.0 - 0.5 * 0.85));
  CHECK_FALSE(recovery.at_floor());
}

TEST_CASE("Recovery governor holds the speed at its floor at the recovery distance past the deadband", "[recovery]")
{
  auto recovery = governor();

  CHECK(recovery.govern(5.0) == Approx(0.15));
  CHECK(recovery.at_floor());
  CHECK(recovery.govern(9.0) == Approx(0.15));
  CHECK(recovery.at_floor());
}

TEST_CASE("Recovery governor leaves the floor when the vehicle comes back toward the path", "[recovery]")
{
  auto recovery = governor();
  recovery.govern(6.0);

  recovery.govern(2.0);

  CHECK_FALSE(recovery.at_floor());
}

TEST_CASE("Recovery governor keeps the full speed when its recovery distance is zero", "[recovery]")
{
  auto recovery = control::RecoveryGovernor{ { .deadband = 1.0, .distance = 0.0, .speed_floor = 0.15 } };

  CHECK(recovery.govern(10.0) == Approx(1.0));
  CHECK_FALSE(recovery.at_floor());
}

TEST_CASE("Recovery governor is not at its floor after a reset", "[recovery]")
{
  auto recovery = governor();
  recovery.govern(6.0);

  recovery.reset();

  CHECK_FALSE(recovery.at_floor());
}
