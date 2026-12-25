#include "mavlink_link/autopilot_clock.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace mavlink_link {

namespace {
  constexpr double nanosecond{ 1e-9 };// [s]
  constexpr double time_tolerance{ 1e-9 };// [s]
  constexpr std::size_t most_open_requests{ 32 };
}// namespace

auto AutopilotClock::request_due(double now) const -> bool
{
  return not offset_ or not last_request_ or now - *last_request_ >= settings_.request_period - time_tolerance;
}

auto AutopilotClock::request(double now) -> TimeSyncSample
{
  last_request_ = now;
  if (open_requests_.size() == most_open_requests) { open_requests_.erase(open_requests_.begin()); }
  open_requests_.push_back(std::llround(now / nanosecond));
  return { .answered_ns = 0, .asked_ns = open_requests_.back() };
}

void AutopilotClock::receive(const TimeSyncSample& answer, double received_at)
{
  const auto request = std::ranges::find(open_requests_, answer.asked_ns);
  if (answer.answered_ns == 0 or request == open_requests_.end()) { return; }
  open_requests_.erase(open_requests_.begin(), std::next(request));
  const double asked_at = static_cast<double>(answer.asked_ns) * nanosecond;
  const Offset measured{ .value = static_cast<double>(answer.answered_ns) * nanosecond - (asked_at + received_at) / 2.0,
    .doubt = std::max(0.0, (received_at - asked_at) / 2.0),
    .measured_at = received_at };
  const double doubt = uncertainty(received_at);
  // Two offsets that cannot both be true: the clock of the autopilot stepped, as at a restart.
  const bool stepped =
    offset_ and std::abs(measured.value - offset_->value) > measured.doubt + doubt + time_tolerance;
  if (not offset_ or stepped or measured.doubt <= doubt) { offset_ = measured; }
}

auto AutopilotClock::local_time(double stamp) const -> std::optional<double>
{
  return offset_.transform([&](const Offset& offset) { return stamp - offset.value; });
}

auto AutopilotClock::uncertainty(double now) const -> double
{
  if (not offset_) { return 0.0; }
  return offset_->doubt + settings_.max_rate_error * std::max(0.0, now - offset_->measured_at);
}

void AutopilotClock::reset()
{
  offset_.reset();
  open_requests_.clear();
  last_request_.reset();
}

}// namespace mavlink_link
