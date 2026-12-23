#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <variant>
#include <vector>

#include "estimation/clock_mapping.hpp"
#include "estimation/replaying_filter.hpp"
#include "synthetic_drive.hpp"

using Catch::Approx;

namespace {

using namespace synthetic;

using SensorReading = std::variant<control::RawImuReading, control::GnssReading>;

struct Arrival
{
  double time{};
  SensorReading reading;
};

// The readings of a drive, each with its delay [s] from the sample to its arrival, in the order of their arrival.
// `imu_delay` takes the index of the IMU reading.
template<typename ImuDelay>
auto arrivals(const Drive& drive, const std::vector<Moment>& moments, ImuDelay imu_delay, double fix_delay)
  -> std::vector<Arrival>
{
  const Mounts mounts;
  std::vector<Arrival> all;
  for (std::size_t index = 1; index < moments.size(); ++index) {
    const auto& moment = moments[index];
    all.push_back({ .time = moment.time + imu_delay(index), .reading = imu_reading(drive, moment, mounts) });
    if (index % readings_per_fix == 0) {
      auto fix = fix_of(moment, drive, mounts);
      // Small errors, so that the result depends on where in time each fix goes in.
      fix.x += 0.02 * std::sin(static_cast<double>(index));
      fix.velocity_north += 0.05 * std::cos(static_cast<double>(index));
      all.push_back({ .time = moment.time + fix_delay, .reading = fix });
    }
  }
  std::ranges::stable_sort(all, {}, &Arrival::time);
  return all;
}

auto in_time(std::size_t) -> double { return 0.0; }

auto filter_at(const Moment& moment, const estimation::ReplayParams& replay = {}) -> estimation::ReplayingFilter
{
  return { params(), start_of(moment), replay };
}

void add_all(estimation::ReplayingFilter& filter, const std::vector<Arrival>& all)
{
  for (const auto& arrival : all) {
    std::visit([&](const auto& reading) { filter.add(reading); }, arrival.reading);
  }
}

void check_same(const estimation::NavigationFilter& left, const estimation::NavigationFilter& right)
{
  CHECK(left.state().time == right.state().time);
  CHECK(left.state().position == right.state().position);
  CHECK(left.state().velocity == right.state().velocity);
  CHECK(left.state().attitude == right.state().attitude);
  CHECK(left.covariance() == right.covariance());
}

}// namespace

TEST_CASE("Replaying filter: readings in time give the result of the filter alone", "[replaying_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 3.0);
  const auto all = arrivals(drive, moments, in_time, 0.0);
  auto replaying = filter_at(moments.front());
  estimation::NavigationFilter alone{ params(), start_of(moments.front()) };

  add_all(replaying, all);
  for (const auto& arrival : all) {
    if (const auto* imu = std::get_if<control::RawImuReading>(&arrival.reading)) { alone.predict(*imu); }
    if (const auto* fix = std::get_if<control::GnssReading>(&arrival.reading)) { alone.correct(*fix); }
  }

  check_same(replaying.filter(), alone);
  CHECK(replaying.dropped() == 0);
}

TEST_CASE("Replaying filter: late fixes give the same result as fixes in time", "[replaying_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 3.05);
  auto on_time = filter_at(moments.front());
  auto late = filter_at(moments.front());
  auto all_late = arrivals(drive, moments, in_time, 0.15);

  add_all(on_time, arrivals(drive, moments, in_time, 0.0));
  add_all(late, all_late);

  check_same(late.filter(), on_time.filter());
  CHECK(late.dropped() == 0);
}

TEST_CASE("Replaying filter: IMU readings that arrive out of order give the same result", "[replaying_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 3.0);
  auto on_time = filter_at(moments.front());
  auto mixed = filter_at(moments.front());

  add_all(on_time, arrivals(drive, moments, in_time, 0.0));
  add_all(mixed, arrivals(drive, moments, [](std::size_t index) { return index % 3 == 0 ? 0.025 : 0.0; }, 0.05));

  check_same(mixed.filter(), on_time.filter());
}

TEST_CASE("Replaying filter: a fix between two IMU readings goes in at its own time", "[replaying_filter]")
{
  // At 4 m/s, a fix that goes in half an IMU period off is 2 cm off.
  const Drive straight{ .yaw = [](double) { return 0.0; },
    .pitch = [](double) { return 0.0; },
    .speed = [](double) { return 4.0; } };
  const auto moments = moments_of(straight, 5.0);
  const Mounts mounts;
  auto filter = filter_at(moments.front());

  for (std::size_t index = 1; index < moments.size(); ++index) {
    filter.add(imu_reading(straight, moments[index], mounts));
    if (index % readings_per_fix == 0) {
      auto fix = fix_of(moments[index], straight, mounts);
      fix.stamp -= 0.5 * imu_period;
      fix.x -= 4.0 * 0.5 * imu_period;
      filter.add(fix);
    }
  }

  CHECK(filter.filter().estimate().state.x == Approx(20.0).margin(0.001));
}

TEST_CASE("Replaying filter: a fix that is newer than the IMU waits for it", "[replaying_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 1.0);
  const Mounts mounts;
  auto early = filter_at(moments.front());
  auto on_time = filter_at(moments.front());
  auto fix = fix_of(moments[50], drive, mounts);
  fix.x += 0.1;

  for (std::size_t index = 1; index <= 60; ++index) {
    if (index == 45) { early.add(fix); }
    early.add(imu_reading(drive, moments[index], mounts));
    on_time.add(imu_reading(drive, moments[index], mounts));
    if (index == 45) { CHECK(early.filter().state().position == on_time.filter().state().position); }
    if (index == 50) { on_time.add(fix); }
  }

  check_same(early.filter(), on_time.filter());
}

TEST_CASE("Replaying filter: corrections of one time give the same result in any order of arrival",
  "[replaying_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 1.0);
  const Mounts mounts;
  auto fix_first = filter_at(moments.front());
  auto fix_last = filter_at(moments.front());
  auto fix = fix_of(moments[50], drive, mounts);
  fix.x += 0.1;
  const estimation::CompassReading compass{ .yaw = 0.2, .deviation = 0.01, .stamp = fix.stamp };
  const estimation::RollingStraight rolling{ .lateral_deviation = 0.05, .stamp = fix.stamp };
  for (std::size_t index = 1; index <= 60; ++index) {
    fix_first.add(imu_reading(drive, moments[index], mounts));
    fix_last.add(imu_reading(drive, moments[index], mounts));
  }

  fix_first.add(fix);
  fix_first.add(compass);
  fix_first.add(rolling);
  fix_last.add(rolling);
  fix_last.add(compass);
  fix_last.add(fix);

  check_same(fix_first.filter(), fix_last.filter());
}

TEST_CASE("Replaying filter: a fix that comes twice counts once", "[replaying_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 1.0);
  auto once = filter_at(moments.front());
  auto twice = filter_at(moments.front());
  const auto all = arrivals(drive, moments, in_time, 0.0);

  add_all(once, all);
  add_all(twice, all);
  twice.add(fix_of(moments[90], drive, Mounts{}));

  check_same(twice.filter(), once.filter());
}

TEST_CASE("Replaying filter: a fix older than the span changes nothing and is counted", "[replaying_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 2.0);
  auto filter = filter_at(moments.front(), { .span = 0.5 });
  add_all(filter, arrivals(drive, moments, in_time, 0.0));
  const auto before = filter.filter();

  filter.add(fix_of(moments[145], drive, Mounts{}));

  check_same(filter.filter(), before);
  CHECK(filter.dropped() == 1);
}

TEST_CASE("Replaying filter: with room for few readings it drops the fixes older than those it keeps",
  "[replaying_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 2.0);
  auto filter = filter_at(moments.front(), { .span = 0.5, .most_readings = 10 });
  add_all(filter, arrivals(drive, moments, in_time, 0.0));
  auto recent = fix_of(moments[195], drive, Mounts{});
  recent.x += 0.1;
  const auto before = filter.filter();

  filter.add(fix_of(moments[185], drive, Mounts{}));
  CHECK(filter.dropped() == 1);
  check_same(filter.filter(), before);
  filter.add(recent);

  CHECK(filter.dropped() == 1);
  CHECK(filter.filter().state().position != before.state().position);
}

TEST_CASE("Replaying filter: with fixes 150 ms late from a clock that is 18 s off and 50 ppm fast it stays on the drive",
  "[replaying_filter]")
{
  constexpr double latency{ 0.15 };
  const auto stamp_of = [](double time) { return 18.0 + (1.0 + 50e-6) * time; };
  const auto drive = winding();
  const auto moments = moments_of(drive, 60.0);
  const Mounts mounts;
  auto filter = filter_at(moments.front());
  estimation::ClockMapping clock{ { .least_latency = latency } };
  double largest_error = 0.0;

  constexpr std::size_t samples_late{ 15 };
  for (std::size_t index = 1; index < moments.size(); ++index) {
    filter.add(imu_reading(drive, moments[index], mounts));
    if (index > samples_late and (index - samples_late) % readings_per_fix == 0) {
      auto fix = fix_of(moments[index - samples_late], drive, mounts);
      const double stamp = stamp_of(fix.stamp);
      clock.observe(stamp, moments[index].time);
      fix.stamp = clock.local_time(stamp).value();
      filter.add(fix);
    }
    const auto state = filter.filter().estimate().state;
    const Eigen::Vector2d error = Eigen::Vector2d{ state.x, state.y } - moments[index].position.head<2>();
    largest_error = std::max(largest_error, error.norm());
  }

  CHECK(largest_error < 0.05);
  CHECK(filter.dropped() == 0);
}
