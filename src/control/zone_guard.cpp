#include "control/zone_guard.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace control {

namespace {
  constexpr double check_step = 0.25;// [m] between the poses that the guard checks
}// namespace

auto ZoneGuard::set_zones(std::vector<costmap::Zone> zones, costmap::Footprint footprint) -> bool
{
  if (zones == zones_ and footprint == footprint_) { return false; }
  zones_ = std::move(zones);
  footprint_ = std::move(footprint);
  return true;
}

void ZoneGuard::check_course(const Path& path)
{
  stretches_.clear();
  course_length_ = path.length();
  closed_ = path.is_closed();
  if (zones_.empty()) { return; }
  const int steps = std::max(1, static_cast<int>(std::ceil(course_length_ / check_step)));
  bool in_stretch = false;
  for (int step = 0; step <= steps; ++step) {
    const double distance = course_length_ * step / steps;
    // The last point of a closed path is its first one.
    const auto point = path.sample(distance);
    const auto broken = costmap::broken_zone(zones_, footprint_, { .x = point.x, .y = point.y, .yaw = point.yaw });
    if (broken and not in_stretch) { stretches_.push_back({ .begin = distance, .end = distance, .kind = *broken }); }
    if (broken) { stretches_.back().end = distance; }
    in_stretch = broken.has_value();
  }
  // A stretch over the start of a closed course goes on from its end.
  if (closed_ and stretches_.size() > 1 and stretches_.front().begin <= 0.0 and stretches_.back().end >= course_length_) {
    stretches_.back().end += stretches_.front().end;
    stretches_.erase(stretches_.begin());
  }
}

auto ZoneGuard::breach(const VehicleState& vehicle) const -> std::optional<costmap::ZoneKind>
{
  return costmap::broken_zone(zones_, footprint_, { .x = vehicle.x, .y = vehicle.y, .yaw = vehicle.yaw });
}

auto ZoneGuard::on_course(double progress, bool leaving) const -> std::optional<ZoneAhead>
{
  const auto endless = [&](const Stretch& stretch) {
    return closed_ ? stretch.end - stretch.begin >= course_length_ : stretch.end >= course_length_;
  };
  // On a closed course, the stretches repeat with each lap. One that began in the lap before can reach the progress.
  std::optional<ZoneAhead> first;
  for (const int lap : { -1, 0, 1 }) {
    if (lap != 0 and not closed_) { continue; }
    for (const auto& stretch : stretches_) {
      const double begin = stretch.begin + lap * course_length_;
      const double end = stretch.end + lap * course_length_;
      if (end < progress) { continue; }
      const bool on_it = begin <= progress + check_step;
      if (on_it and leaving and not endless(stretch)) { continue; }
      const double distance = std::max(begin, progress);
      if (not first or distance < first->distance) { first = ZoneAhead{ .distance = distance, .kind = stretch.kind }; }
    }
  }
  return first;
}

auto ZoneGuard::on_heading(const VehicleState& vehicle, double heading, double radius, double reach, bool leaving) const
  -> std::optional<ZoneAhead>
{
  if (zones_.empty()) { return std::nullopt; }
  constexpr double pivot_step = std::numbers::pi / 36.0;// 5°
  costmap::Pose pose{ .x = vehicle.x, .y = vehicle.y, .yaw = vehicle.yaw };
  double to_turn = std::remainder(heading - vehicle.yaw, 2.0 * std::numbers::pi);
  double distance = 0.0;
  std::optional<costmap::ZoneKind> not_yet_out;
  while (distance <= reach) {
    const auto broken = costmap::broken_zone(zones_, footprint_, pose);
    if (broken and not leaving) { return ZoneAhead{ .distance = distance, .kind = *broken }; }
    leaving = leaving and broken;
    not_yet_out = broken;
    double step = check_step;
    if (std::abs(to_turn) > 1e-9) {
      const double most = radius > 0.0 ? check_step / radius : pivot_step;
      const double turn = std::clamp(to_turn, -most, most);
      step = radius * std::abs(turn);
      pose.yaw += turn;
      to_turn -= turn;
    } else {
      // The outline cannot reach a zone within its clearance less the circumscribed radius.
      const double free = costmap::clearance(zones_, { .x = pose.x, .y = pose.y }) - footprint_.circumscribed_radius();
      step = std::max(check_step, free);
    }
    pose.x += step * std::cos(pose.yaw);
    pose.y += step * std::sin(pose.yaw);
    distance += step;
  }
  if (not_yet_out) { return ZoneAhead{ .distance = 0.0, .kind = *not_yet_out }; }
  return std::nullopt;
}

auto ZoneGuard::room_to_pivot(const VehicleState& vehicle, double heading, double reach) const -> std::optional<double>
{
  if (zones_.empty()) { return std::nullopt; }
  constexpr double drift = 0.25;// [m] how far a turn in place can move the vehicle
  const double needed = footprint_.circumscribed_radius() + drift;
  for (double distance = 0.0; distance <= reach;) {
    const costmap::Point place{ .x = vehicle.x + distance * std::cos(heading),
      .y = vehicle.y + distance * std::sin(heading) };
    const double spare = costmap::clearance(zones_, place) - needed;
    if (spare < 0.0) { return distance; }
    distance += std::max(check_step, spare);
  }
  return std::nullopt;
}

}// namespace control
