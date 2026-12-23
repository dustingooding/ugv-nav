#include "estimation/replaying_filter.hpp"

#include <algorithm>

namespace estimation {

namespace {
  constexpr std::size_t most_waiting{ 32 };

  using Correction = ReplayingFilter::Correction;

  auto time_of(const control::RawImuReading& reading) -> double { return reading.stamp; }
  auto time_of(const Correction& correction) -> double
  {
    return std::visit([](const auto& read) { return read.stamp; }, correction);
  }
  auto time_of(const std::variant<control::RawImuReading, Correction>& reading) -> double
  {
    return std::visit([](const auto& read) { return time_of(read); }, reading);
  }

  // The place of a reading among the readings of one time: the IMU reading brings the state to that time, and each kind
  // of correction has its place, so that the order of arrival has no effect.
  auto place_at_one_time(const std::variant<control::RawImuReading, Correction>& reading) -> std::size_t
  {
    const auto* correction = std::get_if<Correction>(&reading);
    return correction == nullptr ? 0 : 1 + correction->index();
  }
}// namespace

ReplayingFilter::ReplayingFilter(const NavigationFilterParams& filter,
  const NavigationStart& start,
  const ReplayParams& params)
  : params_{ params }, oldest_{ filter, start },
    entries_{ std::max<std::size_t>(params.most_readings, 1), Entry{ .reading = {}, .after = oldest_ } },
    waiting_{ most_waiting, {} }, newest_imu_time_{ start.time }
{}

void ReplayingFilter::add(const control::RawImuReading& reading)
{
  newest_imu_time_ = std::max(newest_imu_time_, reading.stamp);
  insert(reading);
  use_waiting();
  forget_old();
}

void ReplayingFilter::add(const Correction& correction)
{
  if (time_of(correction) <= newest_imu_time_) {
    insert(correction);
    return;
  }
  if (waiting_.full()) {
    waiting_.pop_front();
    ++dropped_;
  }
  waiting_.insert(waiting_.size(), correction);
}

auto ReplayingFilter::filter() const -> const NavigationFilter& { return filter_before(entries_.size()); }

auto ReplayingFilter::filter_before(std::size_t index) const -> const NavigationFilter&
{
  return index == 0 ? oldest_ : entries_[index - 1].after;
}

// Puts a reading in at its time. A second reading of one kind for one time is a copy.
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
  const auto place = place_at_one_time(reading);
  std::size_t index = entries_.size();
  while (index > 0) {
    const auto& earlier = entries_[index - 1].reading;
    if (time_of(earlier) < time) { break; }
    if (time_of(earlier) == time) {
      if (place_at_one_time(earlier) == place) { return; }
      if (place_at_one_time(earlier) < place) { break; }
    }
    --index;
  }
  entries_.insert(index, Entry{ .reading = reading, .after = oldest_ });
  // The corrections just before an IMU reading use that reading to come to their time (see replay_from).
  const bool is_imu = std::holds_alternative<control::RawImuReading>(reading);
  while (is_imu and index > 0 and std::holds_alternative<Correction>(entries_[index - 1].reading)) { --index; }
  replay_from(index);
}

// Does the readings from `index` on again. An IMU reading holds from the reading before it to its own time. A
// correction between two IMU readings thus takes the later one to come to its time.
void ReplayingFilter::replay_from(std::size_t index)
{
  for (; index < entries_.size(); ++index) {
    auto& entry = entries_[index];
    entry.after = filter_before(index);
    if (const auto* imu = std::get_if<control::RawImuReading>(&entry.reading)) {
      entry.after.predict(*imu);
      continue;
    }
    const auto& correction = std::get<Correction>(entry.reading);
    for (std::size_t later = index + 1; later < entries_.size(); ++later) {
      if (const auto* imu = std::get_if<control::RawImuReading>(&entries_[later].reading)) {
        auto to_correction = *imu;
        to_correction.stamp = time_of(correction);
        entry.after.predict(to_correction);
        break;
      }
    }
    std::visit([&](const auto& read) { entry.after.correct(read); }, correction);
  }
}

void ReplayingFilter::use_waiting()
{
  for (std::size_t count = waiting_.size(); count > 0; --count) {
    const auto correction = waiting_[0];
    waiting_.pop_front();
    add(correction);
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
