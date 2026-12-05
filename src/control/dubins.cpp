#include "control/dubins.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>

namespace control {

namespace {

  constexpr double full_turn = 2.0 * std::numbers::pi;

  // An angle in [0, 2π). A turn that is a rounding error less than a full circle becomes zero.
  auto turn_angle(double angle) -> double
  {
    const double wrapped = angle - full_turn * std::floor(angle / full_turn);
    return wrapped > full_turn - 1e-9 ? 0.0 : wrapped;
  }

  // The goal as seen from the start: distance in turning radii, and headings from the line that joins them.
  struct NormalizedJourney
  {
    double distance{};
    double alpha{};// start heading from the line joining start to goal
    double beta{};// goal heading from that line
  };

  using Segment = DubinsPath::Segment;

  struct Word
  {
    std::array<Segment, 3> segments;
    std::array<double, 3> lengths;// in turning radii
  };

  auto left_straight_left(const NormalizedJourney& j) -> std::optional<Word>
  {
    const double squared = 2.0 + j.distance * j.distance - 2.0 * std::cos(j.alpha - j.beta)
                           + 2.0 * j.distance * (std::sin(j.alpha) - std::sin(j.beta));
    if (squared < 0.0) { return std::nullopt; }
    const double heading =
      std::atan2(std::cos(j.beta) - std::cos(j.alpha), j.distance + std::sin(j.alpha) - std::sin(j.beta));
    return Word{ { Segment::left, Segment::straight, Segment::left },
      { turn_angle(heading - j.alpha), std::sqrt(squared), turn_angle(j.beta - heading) } };
  }

  auto right_straight_right(const NormalizedJourney& j) -> std::optional<Word>
  {
    const double squared = 2.0 + j.distance * j.distance - 2.0 * std::cos(j.alpha - j.beta)
                           + 2.0 * j.distance * (std::sin(j.beta) - std::sin(j.alpha));
    if (squared < 0.0) { return std::nullopt; }
    const double heading =
      std::atan2(std::cos(j.alpha) - std::cos(j.beta), j.distance - std::sin(j.alpha) + std::sin(j.beta));
    return Word{ { Segment::right, Segment::straight, Segment::right },
      { turn_angle(j.alpha - heading), std::sqrt(squared), turn_angle(heading - j.beta) } };
  }

  auto left_straight_right(const NormalizedJourney& j) -> std::optional<Word>
  {
    const double squared = -2.0 + j.distance * j.distance + 2.0 * std::cos(j.alpha - j.beta)
                           + 2.0 * j.distance * (std::sin(j.alpha) + std::sin(j.beta));
    if (squared < 0.0) { return std::nullopt; }
    const double straight = std::sqrt(squared);
    const double heading =
      std::atan2(-std::cos(j.alpha) - std::cos(j.beta), j.distance + std::sin(j.alpha) + std::sin(j.beta))
      - std::atan2(-2.0, straight);
    return Word{ { Segment::left, Segment::straight, Segment::right },
      { turn_angle(heading - j.alpha), straight, turn_angle(heading - j.beta) } };
  }

  auto right_straight_left(const NormalizedJourney& j) -> std::optional<Word>
  {
    const double squared = -2.0 + j.distance * j.distance + 2.0 * std::cos(j.alpha - j.beta)
                           - 2.0 * j.distance * (std::sin(j.alpha) + std::sin(j.beta));
    if (squared < 0.0) { return std::nullopt; }
    const double straight = std::sqrt(squared);
    const double heading =
      std::atan2(std::cos(j.alpha) + std::cos(j.beta), j.distance - std::sin(j.alpha) - std::sin(j.beta))
      - std::atan2(2.0, straight);
    return Word{ { Segment::right, Segment::straight, Segment::left },
      { turn_angle(j.alpha - heading), straight, turn_angle(j.beta - heading) } };
  }

  auto right_left_right(const NormalizedJourney& j) -> std::optional<Word>
  {
    const double cosine = (6.0 - j.distance * j.distance + 2.0 * std::cos(j.alpha - j.beta)
                            + 2.0 * j.distance * (std::sin(j.alpha) - std::sin(j.beta)))
                          / 8.0;
    if (std::abs(cosine) > 1.0) { return std::nullopt; }
    const double middle = turn_angle(full_turn - std::acos(cosine));
    const double heading =
      std::atan2(std::cos(j.alpha) - std::cos(j.beta), j.distance - std::sin(j.alpha) + std::sin(j.beta));
    const double first = turn_angle(j.alpha - heading + middle / 2.0);
    return Word{ { Segment::right, Segment::left, Segment::right },
      { first, middle, turn_angle(j.alpha - j.beta - first + middle) } };
  }

  auto left_right_left(const NormalizedJourney& j) -> std::optional<Word>
  {
    const double cosine = (6.0 - j.distance * j.distance + 2.0 * std::cos(j.alpha - j.beta)
                            + 2.0 * j.distance * (std::sin(j.beta) - std::sin(j.alpha)))
                          / 8.0;
    if (std::abs(cosine) > 1.0) { return std::nullopt; }
    const double middle = turn_angle(full_turn - std::acos(cosine));
    const double heading =
      std::atan2(std::cos(j.alpha) - std::cos(j.beta), j.distance + std::sin(j.alpha) - std::sin(j.beta));
    const double first = turn_angle(-j.alpha - heading + middle / 2.0);
    return Word{ { Segment::left, Segment::right, Segment::left },
      { first, middle, turn_angle(j.beta - j.alpha - first + middle) } };
  }

  auto total(const Word& word) -> double { return word.lengths[0] + word.lengths[1] + word.lengths[2]; }

  // The pose after `length` meters along one segment.
  auto advance(const Pose& pose, Segment segment, double length, double turning_radius) -> Pose
  {
    if (segment == Segment::straight) {
      return { pose.x + length * std::cos(pose.yaw), pose.y + length * std::sin(pose.yaw), pose.yaw };
    }
    const double side = segment == Segment::left ? 1.0 : -1.0;
    const double yaw = pose.yaw + side * length / turning_radius;
    return { pose.x + side * turning_radius * (std::sin(yaw) - std::sin(pose.yaw)),
      pose.y - side * turning_radius * (std::cos(yaw) - std::cos(pose.yaw)),
      yaw };
  }

  auto curvature_of(Segment segment, double turning_radius) -> double
  {
    switch (segment) {
    case Segment::left:
      return 1.0 / turning_radius;
    case Segment::right:
      return -1.0 / turning_radius;
    case Segment::straight:
      break;
    }
    return 0.0;
  }

}// namespace

DubinsPath::DubinsPath(Pose start, double turning_radius, std::array<Segment, 3> segments, std::array<double, 3> lengths)
  : start_{ start }, turning_radius_{ turning_radius }, segments_{ segments }, lengths_{ lengths }
{}

auto DubinsPath::length() const -> double { return lengths_[0] + lengths_[1] + lengths_[2]; }

auto DubinsPath::sample(double distance) const -> PathPoint
{
  const double along = std::clamp(distance, 0.0, length());
  Pose pose = start_;
  double remaining = along;
  std::size_t segment = 0;
  for (; segment + 1 < segments_.size() and remaining > lengths_[segment]; ++segment) {
    pose = advance(pose, segments_[segment], lengths_[segment], turning_radius_);
    remaining -= lengths_[segment];
  }
  pose = advance(pose, segments_[segment], remaining, turning_radius_);
  return { .x = pose.x,
    .y = pose.y,
    .yaw = pose.yaw,
    .curvature = curvature_of(segments_[segment], turning_radius_),
    .distance = along };
}

auto shortest_dubins_path(const Pose& start, const Pose& goal, double turning_radius) -> DubinsPath
{
  const double dx = goal.x - start.x;
  const double dy = goal.y - start.y;
  const double line = std::atan2(dy, dx);
  const NormalizedJourney journey{ .distance = std::hypot(dx, dy) / turning_radius,
    .alpha = turn_angle(start.yaw - line),
    .beta = turn_angle(goal.yaw - line) };

  std::optional<Word> shortest;
  for (const auto& candidate : { left_straight_left(journey),
         right_straight_right(journey),
         left_straight_right(journey),
         right_straight_left(journey),
         right_left_right(journey),
         left_right_left(journey) }) {
    if (candidate and (not shortest or total(*candidate) < total(*shortest))) { shortest = candidate; }
  }

  // A word that joins the two poses always exists: the squared straight of LSL is never negative.
  const Word& word = shortest.value();
  return DubinsPath{ start,
    turning_radius,
    word.segments,
    { word.lengths[0] * turning_radius, word.lengths[1] * turning_radius, word.lengths[2] * turning_radius } };
}

}// namespace control
