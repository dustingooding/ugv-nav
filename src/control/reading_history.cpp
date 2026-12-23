#include "control/reading_history.hpp"

#include <algorithm>
#include <iterator>

namespace control {

void ReadingHistory::add(const Reading& reading)
{
  if (not readings_.empty() and reading.measured_at < readings_.back().measured_at) { readings_.clear(); }
  if (not readings_.empty() and reading.measured_at == readings_.back().measured_at) { readings_.pop_back(); }
  readings_.push_back(reading);
  while (readings_.front().measured_at < reading.measured_at - span_) { readings_.pop_front(); }
}

auto ReadingHistory::at(double time) const -> std::optional<Reading>
{
  if (readings_.empty()) { return std::nullopt; }
  if (time >= readings_.back().measured_at) { return readings_.back(); }
  if (time < readings_.front().measured_at) { return std::nullopt; }
  const auto later = std::ranges::find_if(readings_, [time](const Reading& reading) { return reading.measured_at > time; });
  const auto& after = *later;
  const auto& before = *std::prev(later);
  if (before.measured_at == time) { return before; }
  const double fraction = (time - before.measured_at) / (after.measured_at - before.measured_at);
  return Reading{ .value = before.value + fraction * (after.value - before.value),
    .standard_deviation = std::max(before.standard_deviation, after.standard_deviation),
    .measured_at = time,
    .scale_deviation = std::max(before.scale_deviation, after.scale_deviation) };
}

}// namespace control
