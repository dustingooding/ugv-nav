#include "control/path_shift.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <utility>

namespace control {

namespace {
  constexpr double forbidden = std::numeric_limits<double>::infinity();

  // The shift `along` [0 to 1] of the way between two neighboring stations.
  auto between(const ShiftLattice& lattice, const ShiftState& from, const ShiftState& to, double along) -> PathShift::Point
  {
    const double slope_change = to.slope - from.slope;
    return { .offset = lattice.offset_step * (from.offset + 2.0 * from.slope * along + slope_change * along * along),
      .slope = lattice.slope_step() * (from.slope + slope_change * along),
      .curvature = lattice.slope_step() * slope_change / lattice.station };
  }

  // The offset that a vehicle has at the next station: its mean slope between the stations sets it.
  auto next_offset(const ShiftState& from, int next_slope) -> int { return from.offset + from.slope + next_slope; }

  // The price of the ways between the stations.
  class WayPrice
  {
  public:
    WayPrice(const ShiftLattice& lattice, const ShiftGround& ground, const ShiftChoiceParams& params)
      : lattice_{ lattice }, ground_{ ground }, params_{ params },
        samples_{ std::max(1, static_cast<int>(std::ceil(lattice.station / params.sample_spacing))) }
    {}

    // From `station` to the next one. It is infinite where the vehicle must not go.
    auto operator()(int station, const ShiftState& from, const ShiftState& to) -> double
    {
      double sum = 0.0;
      for (int sample = 1; sample <= samples_; ++sample) {
        const double along = static_cast<double>(sample) / samples_;
        const double offset = between(lattice_, from, to, along).offset;
        const double distance = (station + along) * lattice_.station;
        if (std::abs(offset) > ground_.most_offset(distance) + 1e-9) { return forbidden; }
        const double cost = cost_at(station * samples_ + sample, distance, offset);
        if (cost == forbidden) { return forbidden; }
        sum += cost + params_.offset_price * std::abs(offset);
      }
      return sum * lattice_.station / samples_;
    }

    // Of the ground past the last station, for a vehicle that goes on straight from `at_end` there.
    auto beyond(int station, const ShiftState& at_end) -> double
    {
      if (params_.look_beyond <= 0.0) { return 0.0; }
      const double offset = at_end.offset * lattice_.offset_step;
      const double cost = cost_at(station * samples_, station * lattice_.station, offset);
      return params_.look_beyond * (cost + params_.offset_price * std::abs(offset));
    }

  private:
    // The ground under the vehicle does not change much within half a step to the side, so each step is sampled once.
    auto cost_at(int sample, double distance, double offset) -> double
    {
      const int step = static_cast<int>(std::lround(offset / lattice_.offset_step));
      const auto [known, is_new] = costs_.try_emplace({ sample, step }, forbidden);
      if (is_new) { known->second = ground_.cost(distance, step * lattice_.offset_step).value_or(forbidden); }
      return known->second;
    }

    const ShiftLattice& lattice_;
    const ShiftGround& ground_;
    const ShiftChoiceParams& params_;
    int samples_;
    std::map<std::pair<int, int>, double> costs_;
  };

  struct PricedShift
  {
    std::vector<ShiftState> states;
    double price{ forbidden };
  };

  // The present shift over the window, with its price.
  auto kept(const PathShift& present, int first, int last, WayPrice& price) -> PricedShift
  {
    PricedShift shift{ .states = { present.state_at(first) }, .price = 0.0 };
    for (int station = first; station < last; ++station) {
      const auto next = present.state_at(station + 1);
      shift.price += price(station, shift.states.back(), next);
      shift.states.push_back(next);
    }
    shift.price += price.beyond(last, shift.states.back());
    return shift;
  }

  // The cheapest shift from `start` at the station `first` to any offset at `last`, by dynamic programming: for each state
  // at a station, the cheapest way to it.
  auto cheapest(const ShiftLattice& lattice, const ShiftState& start, int first, int last, WayPrice& price) -> PricedShift
  {
    struct Arrival
    {
      double price{ forbidden };
      ShiftState from;
    };
    using Arrivals = std::map<std::pair<int, int>, Arrival>;// by offset and slope

    std::vector<Arrivals> stations{ { { { start.offset, start.slope }, { .price = 0.0, .from = start } } } };
    for (int station = first; station < last; ++station) {
      Arrivals next;
      for (const auto& [key, arrival] : stations.back()) {
        const ShiftState from{ .offset = key.first, .slope = key.second };
        for (int slope = std::max(from.slope - 1, -lattice.most_slope); slope <= std::min(from.slope + 1, lattice.most_slope);
             ++slope) {
          const ShiftState to{ .offset = next_offset(from, slope), .slope = slope };
          const double total = arrival.price + price(station, from, to);
          if (total == forbidden) { continue; }
          auto& best = next[{ to.offset, to.slope }];
          if (total < best.price) { best = { .price = total, .from = from }; }
        }
      }
      stations.push_back(std::move(next));
    }

    PricedShift shift;
    ShiftState state;
    for (const auto& [key, arrival] : stations.back()) {
      if (key.second != 0) { continue; }
      const ShiftState at_end{ .offset = key.first, .slope = 0 };
      const double total = arrival.price + price.beyond(last, at_end);
      if (total >= shift.price) { continue; }
      shift.price = total;
      state = at_end;
    }
    if (shift.price == forbidden) { return shift; }
    for (auto station = stations.size(); station-- > 0;) {
      shift.states.push_back(state);
      state = stations[station].at({ state.offset, state.slope }).from;
    }
    std::ranges::reverse(shift.states);
    return shift;
  }

  // Whether a shift is between the path and another one, or on either, at each of the same stations.
  auto is_toward_path(const std::vector<ShiftState>& shift, const std::vector<ShiftState>& other) -> bool
  {
    return std::ranges::equal(shift, other, [](const auto& first, const auto& second) {
      return first.offset >= std::min(0, second.offset) and first.offset <= std::max(0, second.offset);
    });
  }
}// namespace

auto ShiftLattice::within(double curvature, double steepest, double offset_step) -> ShiftLattice
{
  ShiftLattice lattice{ .station = std::sqrt(2.0 * offset_step / curvature), .offset_step = offset_step };
  lattice.most_slope = std::max(1, static_cast<int>(std::floor(steepest / lattice.slope_step() + 1e-9)));
  return lattice;
}

auto ShiftLattice::station_after(double distance) const -> int
{
  return static_cast<int>(std::ceil(distance / station - 1e-9));
}

auto PathShift::state_at(int station) const -> ShiftState
{
  if (states.empty()) { return {}; }
  const int index = station - first;
  if (index < 0) { return { .offset = states.front().offset, .slope = 0 }; }
  if (index >= static_cast<int>(states.size())) { return { .offset = states.back().offset, .slope = 0 }; }
  return states[static_cast<std::size_t>(index)];
}

auto PathShift::at(double distance) const -> Point
{
  if (states.empty()) { return {}; }
  const double stations = distance / lattice.station;
  const int before = static_cast<int>(std::floor(stations));
  if (before < first) { return { .offset = lattice.offset_step * states.front().offset }; }
  if (before >= first + static_cast<int>(states.size()) - 1) { return { .offset = lattice.offset_step * states.back().offset }; }
  return between(lattice, state_at(before), state_at(before + 1), stations - before);
}

auto PathShift::is_none() const -> bool
{
  return std::ranges::all_of(states, [](const auto& state) { return state == ShiftState{}; });
}

auto choose_shift(const PathShift& present,
  const ShiftGround& ground,
  const ShiftChoiceParams& params,
  double start,
  double end) -> std::optional<PathShift>
{
  const auto& lattice = present.lattice;
  // A vehicle that slid back behind the present shift takes it up again at its first station.
  const int first = std::max(lattice.station_after(start), present.states.empty() ? lattice.station_after(start) : present.first);
  const int last = std::max(first + 1, static_cast<int>(std::floor(end / lattice.station)));
  WayPrice price{ lattice, ground, params };
  auto as_it_is = kept(present, first, last, price);
  auto best = cheapest(lattice, present.state_at(first), first, last, price);
  if (as_it_is.price == forbidden and best.price == forbidden) { return std::nullopt; }

  const bool changes = best.price < as_it_is.price - (is_toward_path(best.states, as_it_is.states) ? 1e-6 : params.least_gain);
  PathShift chosen{ .lattice = lattice, .first = first, .states = {} };
  // The vehicle is still before the first station, on the present shift.
  if (const auto before = present.state_at(first - 1); not present.states.empty() and first > present.first) {
    chosen.first = first - 1;
    chosen.states.push_back(before);
  }
  const auto& states = changes ? best.states : as_it_is.states;
  chosen.states.insert(chosen.states.end(), states.begin(), states.end());
  return chosen;
}

}// namespace control
