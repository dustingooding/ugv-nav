#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "mavlink_link/codec.hpp"

namespace mavlink_link {

struct AutopilotClockSettings
{
  double request_period{ 1.0 };// [s] between two time requests, once an answer came
  double max_rate_error{ 1e-4 };// the largest rate error between the two clocks (1e-4: 100 ppm)
};

// Gives the local time of the stamps of the autopilot. The companion asks for the time of the autopilot with TIMESYNC,
// and the autopilot answers with its boot time and the time of the request. The answer comes from between the request
// and its arrival, so the middle of the round trip gives the offset, wrong by at most half the round trip. The clock
// keeps the offset with the least doubt. The doubt of an old offset grows by the largest rate error.
class AutopilotClock
{
public:
  explicit AutopilotClock(AutopilotClockSettings settings = {}) : settings_{ settings } {}

  // Whether to send a request at the local time `now` [s]: each time until the first answer, then once a period.
  [[nodiscard]] auto request_due(double now) const -> bool;
  // The request to send at the local time `now` [s].
  auto request(double now) -> TimeSyncSample;
  // An answer that arrived at the local time `received_at` [s]. On a slow link it can come after the next request. A
  // request of another system, or an answer to a request that this clock did not send, changes nothing.
  void receive(const TimeSyncSample& answer, double received_at);

  // [s] The local time of `stamp` [s] of the autopilot. Empty before the first answer.
  [[nodiscard]] auto local_time(double stamp) const -> std::optional<double>;
  // [s] The most that the local time can be wrong at the local time `now`. Zero before the first answer.
  [[nodiscard]] auto uncertainty(double now) const -> double;
  void reset();

private:
  struct Offset
  {
    double value{};// [s] the time of the autopilot minus the local time
    double doubt{};// [s] half the round trip
    double measured_at{};// [s] local time
  };

  AutopilotClockSettings settings_;
  std::optional<Offset> offset_;
  std::vector<std::int64_t> open_requests_;// the times of the latest requests that have no answer yet, oldest first
  std::optional<double> last_request_;// [s]
};

}// namespace mavlink_link
