#include "estimation/replaying_filter.hpp"

#include <algorithm>

namespace estimation {

namespace {
  constexpr std::size_t most_waiting_fixes{ 8 };

  template<typename Reading> auto time_of(const Reading& reading) -> double
  {
    return std::visit([](const auto& read) { return read.stamp; }, reading);
  }
}// namespace

ReplayingFilter::ReplayingFilter(const NavigationFilterParams& filter,
  const NavigationStart& start,
  const ReplayParams& params)
  : params_{ params }, oldest_{ filter, start },
    entries_{ std::max<std::size_t>(params.most_readings, 1), Entry{ .reading = {}, .after = oldest_ } },
    waiting_{ most_waiting_fixes, {} }, newest_imu_time_{ start.time }
{}

void ReplayingFilter::add(const control::RawImuReading& reading)
{
  newest_imu_time_ = std::max(newest_imu_time_, reading.stamp);
  insert(reading);
  use_waiting_fixes();
  forget_old();
}

void ReplayingFilter::add(const control::GnssReading& fix)
{
  if (fix.stamp <= newest_imu_time_) {
    insert(fix);
    return;
  }
  if (waiting_.full()) {
    waiting_.pop_front();
    ++dropped_;
  }
  waiting_.insert(waiting_.size(), fix);
}

auto ReplayingFilter::filter() const -> const NavigationFilter& { return filter_before(entries_.size()); }

auto ReplayingFilter::filter_before(std::size_t index) const -> const NavigationFilter&
{
  return index == 0 ? oldest_ : entries_[index - 1].after;
}

// Puts a reading in at its time. At one time, the IMU reading comes before the fix, which corrects the state there. A
// second reading of one kind for one time is a copy.
void ReplayingFilter::insert(const Reading& reading)
{
  if (entries_.full()) {
    oldest_ = entries_[0].after;
    entries_.pop_front();
  }
  const double time = time_of(reading);
  if (time < oldest_.state().time) {
    ++dropped_;
    return;
  }
  const bool is_imu = std::holds_alternative<control::RawImuReading>(reading);
  std::size_t index = entries_.size();
  while (index > 0) {
    const auto& earlier = entries_[index - 1].reading;
    if (time_of(earlier) < time) { break; }
    if (time_of(earlier) == time) {
      if (earlier.index() == reading.index()) { return; }
      if (not is_imu) { break; }
    }
    --index;
  }
  entries_.insert(index, Entry{ .reading = reading, .after = oldest_ });
  // The fixes just before an IMU reading use that reading to come to their time (see replay_from).
  const auto fix_before = [&] {
    return index > 0 and std::holds_alternative<control::GnssReading>(entries_[index - 1].reading);
  };
  while (is_imu and fix_before()) { --index; }
  replay_from(index);
}

// Does the readings from `index` on again. An IMU reading holds from the reading before it to its own time. A fix
// between two IMU readings thus takes the later one to come to its time.
void ReplayingFilter::replay_from(std::size_t index)
{
  for (; index < entries_.size(); ++index) {
    auto& entry = entries_[index];
    entry.after = filter_before(index);
    if (const auto* imu = std::get_if<control::RawImuReading>(&entry.reading)) {
      entry.after.predict(*imu);
      continue;
    }
    const auto& fix = std::get<control::GnssReading>(entry.reading);
    for (std::size_t later = index + 1; later < entries_.size(); ++later) {
      if (const auto* imu = std::get_if<control::RawImuReading>(&entries_[later].reading)) {
        auto to_fix = *imu;
        to_fix.stamp = fix.stamp;
        entry.after.predict(to_fix);
        break;
      }
    }
    entry.after.correct(fix);
  }
}

void ReplayingFilter::use_waiting_fixes()
{
  for (std::size_t count = waiting_.size(); count > 0; --count) {
    const auto fix = waiting_[0];
    waiting_.pop_front();
    add(fix);
  }
}

void ReplayingFilter::forget_old()
{
  while (entries_.size() > 1 and time_of(entries_[0].reading) < newest_imu_time_ - params_.span) {
    oldest_ = entries_[0].after;
    entries_.pop_front();
  }
}

}// namespace estimation
