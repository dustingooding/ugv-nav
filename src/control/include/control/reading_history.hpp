#pragma once

#include <deque>
#include <optional>

#include "control/state_estimate.hpp"

namespace control {

// The recent readings of one sensor, so that the controller can compare them with an estimate for an earlier time.
class ReadingHistory
{
public:
  // `span` [s]: how far back from the newest reading the history keeps readings.
  explicit ReadingHistory(double span) : span_{ span } {}

  // Adds a reading. A reading of the same time as the newest replaces it. A reading older than the newest starts the
  // history again, as after a restart of the clock.
  void add(const Reading& reading);

  // The reading at `time`: the newest at or after its time, and between two readings the straight line between them,
  // with the larger of their standard deviations. Empty before the oldest reading that the history keeps.
  [[nodiscard]] auto at(double time) const -> std::optional<Reading>;

  void reset() { readings_.clear(); }

private:
  double span_{};
  std::deque<Reading> readings_;
};

}// namespace control
