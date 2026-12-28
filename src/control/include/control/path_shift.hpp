#pragma once

#include <functional>
#include <optional>
#include <vector>

namespace control {

// The steps in which a vehicle can shift to the side of its path. The lattice has stations at whole multiples of
// `station` along the path. At each station, the shift has an offset and a slope in whole steps. The slope changes by at
// most one step from a station to the next, so the shift bends no more than `curvature`.
struct ShiftLattice
{
  double station{ 3.0 };// [m] between two stations along the path
  double offset_step{ 0.1 };// [m]
  int most_slope{ 3 };// steps

  // The lattice for a shift that bends no more than `curvature` [1/m] and leaves the path at a slope of `steepest` [m/m]
  // at most (at least one step).
  static auto within(double curvature, double steepest, double offset_step) -> ShiftLattice;

  [[nodiscard]] auto slope_step() const -> double { return 2.0 * offset_step / station; }// [m/m]
  [[nodiscard]] auto curvature() const -> double { return slope_step() / station; }// [1/m]
  // The first station at or after `distance` [m].
  [[nodiscard]] auto station_after(double distance) const -> int;

  auto operator==(const ShiftLattice&) const -> bool = default;
};

// The shift at a station, in steps of the lattice. The offset is positive to the left of the path.
struct ShiftState
{
  int offset{};
  int slope{};

  auto operator==(const ShiftState&) const -> bool = default;
};

// How far a vehicle drives beside its path, over the distance along the path. Before the first station and after the last
// one, it keeps the offset there.
struct PathShift
{
  struct Point
  {
    double offset{};// [m] positive to the left of the path
    double slope{};// [m/m] change of the offset along the path
    double curvature{};// [1/m] change of the slope along the path
  };

  ShiftLattice lattice{};
  int first{};// the station of the first state
  std::vector<ShiftState> states{};// empty: no shift anywhere

  [[nodiscard]] auto at(double distance) const -> Point;
  // The state at a station. After the last one, the vehicle goes on straight, beside the path.
  [[nodiscard]] auto state_at(int station) const -> ShiftState;
  [[nodiscard]] auto is_none() const -> bool;

  auto operator==(const PathShift&) const -> bool = default;
};

// What a vehicle meets ahead, for choose_shift.
struct ShiftGround
{
  // The cost of the ground under the vehicle at `distance` [m] along the path and `offset` [m] beside it, or empty where
  // the vehicle must not go.
  std::function<std::optional<double>(double distance, double offset)> cost;
  // [m] The most that the vehicle may be beside the path at `distance`, to each side.
  std::function<double(double distance)> most_offset;
};

struct ShiftChoiceParams
{
  // The price of 1 m beside the path, for each meter along it, in the units of the cost. It brings the vehicle back.
  double offset_price{ 2.0 };
  // [cost · m] A new shift must be cheaper than the present one by this much over the window. A shift between
  // the present one and the path only has to be cheaper.
  double least_gain{ 200.0 };
  // [m] The ground at the end of the window counts as if it went on this far. So a shift that only reaches better ground
  // near the end of the window can pay.
  double look_beyond{ 0.0 };
  double sample_spacing{ 1.0 };// [m] along the path between two places where the cost counts
};

// The shift for the path from `start` to `end` [m] along it: the cheapest one on the lattice, or `present` when the
// cheapest one does not gain enough (see ShiftChoiceParams::least_gain). Until the first station after `start`, the vehicle keeps the present shift.
// The shift ends straight, beside the path or on it. Empty when the vehicle cannot drive any shift from there, `present`
// included.
auto choose_shift(const PathShift& present,
  const ShiftGround& ground,
  const ShiftChoiceParams& params,
  double start,
  double end) -> std::optional<PathShift>;

}// namespace control
