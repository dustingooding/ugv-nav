#include "costmap/learned_ground.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <ranges>
#include <utility>

#include "polygon.hpp"

namespace costmap {

namespace {
  // The most confidence that a reading can give a cell. It keeps the odds finite for a reading with no spread.
  constexpr double most_confidence = 1.0 - 1e-9;

  // The position of `point` (in `map`) in the frame of `pose`.
  auto in_frame_of(const Pose& pose, Point point) -> Point
  {
    const double dx = point.x - pose.x;
    const double dy = point.y - pose.y;
    const double cosine = std::cos(pose.yaw);
    const double sine = std::sin(pose.yaw);
    return { .x = cosine * dx + sine * dy, .y = -sine * dx + cosine * dy };
  }

  // The distance from `point` (in base_link) to the outline: positive inside, negative outside. An empty outline is a
  // point at base_link.
  auto signed_distance(const Footprint& footprint, Point point) -> double
  {
    if (footprint.outline.empty()) { return -std::hypot(point.x, point.y); }
    const double distance = distance_to_boundary(footprint.outline, point);
    return footprint.contains(point) ? distance : -distance;
  }

  // The chance that a point at `distance` inside the outline (negative: outside) is under it, for a position of
  // standard deviation `tolerance`. Without a tolerance, the cells with their centers inside the outline are under it.
  auto chance_under(double distance, double tolerance) -> double
  {
    if (tolerance <= 0.0) { return distance >= 0.0 ? 1.0 : 0.0; }
    return 0.5 * std::erfc(-distance / (tolerance * std::numbers::sqrt2));
  }
}// namespace

auto join(const Area& first, const Area& second) -> Area
{
  return { .lower_left = { .x = std::min(first.lower_left.x, second.lower_left.x),
             .y = std::min(first.lower_left.y, second.lower_left.y) },
    .upper_right = { .x = std::max(first.upper_right.x, second.upper_right.x),
      .y = std::max(first.upper_right.y, second.upper_right.y) } };
}

LearnedGround::LearnedGround(GridGeometry geometry, Footprint footprint, LearnedGroundParams params)
  : geometry_{ geometry }, footprint_{ std::move(footprint) }, params_{ params }
{}

auto LearnedGround::add(const GroundReading& reading, const GroundMap& map) -> std::optional<Area>
{
  const double spread = spread_of(reading.property);
  const double variance = reading.tolerance * reading.tolerance;
  const double reading_confidence = spread * spread / (spread * spread + variance);
  auto& cells = reading.property == GroundProperty::grip ? grip_ : drag_;

  const double reach = footprint_.circumscribed_radius() + 4.0 * reading.position_tolerance + geometry_.resolution;
  const auto window = geometry_.cells_touching(
    { .x = reading.pose.x - reach, .y = reading.pose.y - reach }, { .x = reading.pose.x + reach, .y = reading.pose.y + reach });
  std::optional<Area> changed;
  for (int row = window.first.row; row <= window.last.row; ++row) {
    for (int column = window.first.column; column <= window.last.column; ++column) {
      const Cell cell{ .column = column, .row = row };
      const auto center = geometry_.center(cell);
      const bool at_base_link = geometry_.cell_at(reading.pose.x, reading.pose.y) == cell;
      const double distance = signed_distance(footprint_, in_frame_of(reading.pose, center));
      const double chance = at_base_link and footprint_.outline.empty()
                              ? 1.0
                              : chance_under(distance, reading.position_tolerance);
      if (chance < params_.least_presence or chance <= 0.0) { continue; }
      if (reading.least) {
        const auto ground = map.at(center.x, center.y);
        const auto& known = reading.property == GroundProperty::grip ? ground.grip : ground.drag;
        if (known.value >= reading.value) { continue; }
      }
      const double confidence = std::min(reading_confidence * chance, most_confidence);
      const double information = confidence / (1.0 - confidence) / (spread * spread);
      add_to_cell(cells[geometry_.index(cell)], reading.sequence, reading.value, information);
      const double half = 0.5 * geometry_.resolution;
      const Area cell_area{ .lower_left = { .x = center.x - half, .y = center.y - half },
        .upper_right = { .x = center.x + half, .y = center.y + half } };
      changed = changed ? join(*changed, cell_area) : cell_area;
    }
  }
  return changed;
}

void LearnedGround::add_to_cell(PropertyCell& cell, std::uint64_t sequence, double value, double information)
{
  const bool same_pass = cell.pass_information > 0.0 and sequence <= cell.last_sequence + 1;
  if (not same_pass) {
    cell.information += cell.pass_information;
    cell.weighted += cell.pass_information * cell.pass_value;
    cell.pass_information = 0.0;
  }
  if (information > cell.pass_information) {
    cell.pass_information = information;
    cell.pass_value = value;
  }
  cell.last_sequence = std::max(cell.last_sequence, sequence);
}

auto LearnedGround::sample(double x, double y) const -> GroundSample
{
  const auto cell = geometry_.cell_at(x, y);
  if (not cell) { return {}; }
  const auto index = geometry_.index(*cell);
  return { .grip = estimate_of(grip_, index, GroundProperty::grip), .drag = estimate_of(drag_, index, GroundProperty::drag) };
}

auto LearnedGround::least_grip(double confidence) const -> std::optional<LeastGrip>
{
  std::optional<LeastGrip> least;
  for (const auto& index : grip_ | std::views::keys) {
    const auto grip = estimate_of(grip_, index, GroundProperty::grip);
    if (not grip or grip->confidence < confidence or (least and least->grip.value <= grip->value)) { continue; }
    least = LeastGrip{ .center = center_of(index), .grip = *grip };
  }
  return least;
}

void LearnedGround::forget()
{
  grip_.clear();
  drag_.clear();
}

void LearnedGround::forget_beyond(Point place, double distance)
{
  const auto far = [&](const auto& item) {
    const auto center = center_of(item.first);
    return std::hypot(center.x - place.x, center.y - place.y) > distance;
  };
  std::erase_if(grip_, far);
  std::erase_if(drag_, far);
}

auto LearnedGround::center_of(std::size_t index) const -> Point
{
  const auto columns = static_cast<std::size_t>(geometry_.columns);
  return geometry_.center({ .column = static_cast<int>(index % columns), .row = static_cast<int>(index / columns) });
}

auto LearnedGround::spread_of(GroundProperty property) const -> double
{
  return property == GroundProperty::grip ? params_.grip_spread : params_.drag_spread;
}

auto LearnedGround::estimate_of(const std::unordered_map<std::size_t, PropertyCell>& cells,
  std::size_t index,
  GroundProperty property) const -> std::optional<Estimate>
{
  const auto found = cells.find(index);
  if (found == cells.end()) { return std::nullopt; }
  const auto& cell = found->second;
  const double information = cell.information + cell.pass_information;
  if (information <= 0.0) { return std::nullopt; }
  const double value = (cell.weighted + cell.pass_information * cell.pass_value) / information;
  const double spread = spread_of(property);
  const double odds = information * spread * spread;
  return Estimate{ .value = value, .confidence = odds / (1.0 + odds) };
}

auto learned_source(std::shared_ptr<const LearnedGround> learned) -> GroundSource
{
  return [learned = std::move(learned)](double x, double y) { return learned->sample(x, y); };
}

}// namespace costmap
