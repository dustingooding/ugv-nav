#include "costmap/sensed_ground.hpp"

#include <utility>

namespace costmap {

namespace {
  auto within(Point first, Point second, double distance) -> bool
  {
    const double dx = first.x - second.x;
    const double dy = first.y - second.y;
    return dx * dx + dy * dy <= distance * distance;
  }
}// namespace

SensedGround::SensedGround(GroundMap sensor, double range, GridGeometry lattice)
  : sensor_{ std::move(sensor) }, range_{ range }, lattice_{ lattice }
{}

auto SensedGround::sense(Point vehicle, const GridGeometry& window) -> std::vector<Point>
{
  if (last_ and last_->window == window and within(vehicle, last_->vehicle, 0.5 * lattice_.resolution)) { return {}; }
  forget_off(window);

  std::vector<Point> seen;
  const auto near = window.cells_touching(
    { .x = vehicle.x - range_, .y = vehicle.y - range_ }, { .x = vehicle.x + range_, .y = vehicle.y + range_ });
  for (int row = near.first.row; row <= near.last.row; ++row) {
    for (int column = near.first.column; column <= near.last.column; ++column) {
      const auto center = window.center({ .column = column, .row = row });
      if (not within(center, vehicle, range_) or seen_last(center)) { continue; }
      const auto cell = lattice_.cell_at(center.x, center.y);
      if (not cell) { continue; }
      const auto [known, is_new] = cells_.try_emplace(lattice_.index(*cell));
      if (not is_new) { continue; }
      known->second = known_of(sensor_.at(center.x, center.y));
      seen.push_back(center);
    }
  }
  last_ = Sensed{ .vehicle = vehicle, .window = window };
  return seen;
}

void SensedGround::forget()
{
  cells_.clear();
  last_.reset();
}

auto SensedGround::seen_last(Point center) const -> bool
{
  return last_ and within(center, last_->vehicle, range_) and last_->window.cell_at(center.x, center.y);
}

auto SensedGround::sample(double x, double y) const -> GroundSample
{
  const auto cell = lattice_.cell_at(x, y);
  if (not cell) { return {}; }
  const auto found = cells_.find(lattice_.index(*cell));
  return found == cells_.end() ? GroundSample{} : found->second;
}

void SensedGround::forget_off(const GridGeometry& window)
{
  if (not last_ or last_->window == window) { return; }
  // The cells that the vehicle knows are all on the last window.
  const auto& before = last_->window;
  for (int row = 0; row < before.rows; ++row) {
    for (int column = 0; column < before.columns; ++column) {
      const auto center = before.center({ .column = column, .row = row });
      if (window.cell_at(center.x, center.y)) { continue; }
      if (const auto cell = lattice_.cell_at(center.x, center.y)) { cells_.erase(lattice_.index(*cell)); }
    }
  }
}

auto sensed_source(std::shared_ptr<const SensedGround> sensed) -> GroundSource
{
  return [sensed = std::move(sensed)](double x, double y) { return sensed->sample(x, y); };
}

}// namespace costmap
