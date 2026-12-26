#include "costmap/search.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <numbers>
#include <queue>
#include <ranges>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace costmap {

namespace {
  constexpr int heading_bins = 72;
  constexpr double heading_step = 2.0 * std::numbers::pi / heading_bins;
  constexpr std::size_t max_expansions = 2'000'000;
  // [m/rad] what a turn in place counts, as a length.
  constexpr double pivot_cost = 1.0;
  constexpr std::size_t shot_interval = 10;
  constexpr std::size_t poses_between_cancel_checks = 1'000;
  // The poses that lead into the goal, driven back from it: with more of them, the goal counts as open.
  constexpr std::size_t open_goal_poses = 5'000;
  constexpr double infinite = std::numeric_limits<double>::infinity();

  auto wrapped(double angle) -> double { return std::remainder(angle, 2.0 * std::numbers::pi); }

  // The angle in [0, 2π).
  auto two_pi_mod(double angle) -> double
  {
    const double turn = 2.0 * std::numbers::pi;
    const double result = std::fmod(angle, turn);
    return result < 0.0 ? result + turn : result;
  }

  auto distance(const Pose& pose, Point point) -> double { return std::hypot(point.x - pose.x, point.y - pose.y); }

  // The factor on the length of a step over ground of `cost`.
  auto cost_factor(double cost, const SearchParams& params) -> double
  {
    return 1.0 + params.cost_penalty * std::min(cost, static_cast<double>(max_graded)) / max_graded;
  }

  // A Dubins path: three segments, each a left arc (L), a right arc (R) or a straight line (S).
  struct Word
  {
    std::array<char, 3> kinds;
    std::array<double, 3> lengths;// angles for arcs, distance over the radius for a line
  };

  auto word_length(const Word& word) -> double { return word.lengths[0] + word.lengths[1] + word.lengths[2]; }

  // The six Dubins words from `from` to `goal` at `radius` that exist (Shkel and Lumelsky). Lengths in radii.
  auto dubins_words(const Pose& from, const Pose& goal, double radius) -> std::vector<Word>
  {
    const double dx = goal.x - from.x;
    const double dy = goal.y - from.y;
    const double d = std::hypot(dx, dy) / radius;
    const double theta = std::atan2(dy, dx);
    const double a = two_pi_mod(from.yaw - theta);
    const double b = two_pi_mod(goal.yaw - theta);
    const double sa = std::sin(a);
    const double sb = std::sin(b);
    const double ca = std::cos(a);
    const double cb = std::cos(b);
    const double cab = std::cos(a - b);
    std::vector<Word> words;
    if (const double p2 = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sa - sb); p2 >= 0.0) {
      const double tmp = std::atan2(cb - ca, d + sa - sb);
      words.push_back({ { 'L', 'S', 'L' }, { two_pi_mod(-a + tmp), std::sqrt(p2), two_pi_mod(b - tmp) } });
    }
    if (const double p2 = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sb - sa); p2 >= 0.0) {
      const double tmp = std::atan2(ca - cb, d - sa + sb);
      words.push_back({ { 'R', 'S', 'R' }, { two_pi_mod(a - tmp), std::sqrt(p2), two_pi_mod(-b + tmp) } });
    }
    if (const double p2 = -2.0 + d * d + 2.0 * cab + 2.0 * d * (sa + sb); p2 >= 0.0) {
      const double p = std::sqrt(p2);
      const double tmp = std::atan2(-ca - cb, d + sa + sb) - std::atan2(-2.0, p);
      words.push_back({ { 'L', 'S', 'R' }, { two_pi_mod(-a + tmp), p, two_pi_mod(-b + tmp) } });
    }
    if (const double p2 = -2.0 + d * d + 2.0 * cab - 2.0 * d * (sa + sb); p2 >= 0.0) {
      const double p = std::sqrt(p2);
      const double tmp = std::atan2(ca + cb, d - sa - sb) - std::atan2(2.0, p);
      words.push_back({ { 'R', 'S', 'L' }, { two_pi_mod(a - tmp), p, two_pi_mod(b - tmp) } });
    }
    if (const double c = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sa - sb)) / 8.0; std::abs(c) <= 1.0) {
      const double p = two_pi_mod(2.0 * std::numbers::pi - std::acos(c));
      const double t = two_pi_mod(a - std::atan2(ca - cb, d - sa + sb) + 0.5 * p);
      words.push_back({ { 'R', 'L', 'R' }, { t, p, two_pi_mod(a - b - t + p) } });
    }
    if (const double c = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sb - sa)) / 8.0; std::abs(c) <= 1.0) {
      const double p = two_pi_mod(2.0 * std::numbers::pi - std::acos(c));
      const double t = two_pi_mod(-a - std::atan2(ca - cb, d + sa - sb) + 0.5 * p);
      words.push_back({ { 'L', 'R', 'L' }, { t, p, two_pi_mod(b - a - t + p) } });
    }
    return words;
  }

  // The cost to reach the goal, or the nearest free cell with no goal, from each cell, 8-connected over the cell costs. Lethal cells are closed. A path may leave
  // the cells of the inscribed cost but not enter them, so each of them has the cost of its way out. The footprint never costs less than the cell of base_link, so this does not overestimate the search
  // cost by more than the 8-connected detour.
  class CellHeuristic
  {
  public:
    CellHeuristic(const Costmap& map, std::optional<Point> goal, const SearchParams& params)
      : geometry_{ map.geometry() }, costs_{ geometry_, infinite, map.area_filter() }
    {
      using Entry = std::pair<double, Cell>;
      const auto later = [](const Entry& a, const Entry& b) { return a.first > b.first; };
      std::priority_queue<Entry, std::vector<Entry>, decltype(later)> queue{ later };
      const auto start_from = [&](Cell cell) {
        if (cost_of(map, cell) >= inscribed) { return; }
        costs_[cell] = 0.0;
        queue.push({ 0.0, cell });
      };
      if (not goal) {
        for (const auto& tile : costs_.tiles()) {
          for (int row = tile.first.row; row <= tile.last.row; ++row) {
            for (int column = tile.first.column; column <= tile.last.column; ++column) {
              start_from({ .column = column, .row = row });
            }
          }
        }
      } else if (const auto goal_cell = geometry_.cell_at(goal->x, goal->y); goal_cell and map.holds(*goal_cell)) {
        start_from(*goal_cell);
      }
      while (not queue.empty()) {
        const auto [cost, cell] = queue.top();
        queue.pop();
        if (cost > costs_[cell]) { continue; }
        for (int dc = -1; dc <= 1; ++dc) {
          for (int dr = -1; dr <= 1; ++dr) {
            const Cell next{ .column = cell.column + dc, .row = cell.row + dr };
            if ((dc == 0 and dr == 0) or not map.holds(next) or not leads_to(map, next, cell)) { continue; }
            const auto center = geometry_.center(next);
            const double step = geometry_.resolution * std::hypot(dc, dr);
            const double next_cost = cost + step * cost_factor(map.at(center.x, center.y)->value, params);
            auto& known = costs_[next];
            if (next_cost < known) {
              known = next_cost;
              queue.push({ next_cost, next });
            }
          }
        }
      }
    }

    [[nodiscard]] auto at(const Pose& pose) const -> double
    {
      const auto cell = geometry_.cell_at(pose.x, pose.y);
      return cell and costs_.holds(*cell) ? costs_[*cell] : infinite;
    }

  private:
    // Whether a path may go from `from` to its neighbor `to`.
    [[nodiscard]] auto leads_to(const Costmap& map, Cell from, Cell to) const -> bool
    {
      const double cost = cost_of(map, from);
      return cost < inscribed ? cost_of(map, to) < inscribed : cost < lethal;
    }

    [[nodiscard]] auto cost_of(const Costmap& map, Cell cell) const -> double
    {
      const auto center = geometry_.center(cell);
      return map.at(center.x, center.y)->value;
    }

    GridGeometry geometry_;
    TileGrid<double> costs_;
  };

  // A move of base_link: its poses after the start, at about half a cell apart, and its cost.
  struct Move
  {
    std::vector<Pose> poses;
    double cost{};
  };

  class HybridSearch
  {
  public:
    // With no goal, the search ends at the first pose off the inscribed cells.
    HybridSearch(const Costmap& map,
      std::optional<Point> goal,
      std::optional<double> goal_yaw,
      const SearchParams& params)
      : map_{ map }, goal_{ goal.value_or(Point{}) }, any_free_pose_{ not goal }, goal_yaw_{ goal_yaw }, params_{ params }, heuristic_{ map, goal, params },
        sub_step_{ 0.5 * map.geometry().resolution }
    {
      // An arc turns at least one heading bin and is at least a cell diagonal long, so that a move leaves its cell.
      const double least_length = std::numbers::sqrt2 * map.geometry().resolution;
      if (params.turning_radius > 0.0) {
        const double bins = std::max(1.0, std::ceil(least_length / (params.turning_radius * heading_step)));
        arc_angle_ = bins * heading_step;
        move_length_ = params.turning_radius * arc_angle_;
      } else {
        move_length_ = least_length;
      }
      shot_distance_ = std::max(10.0, 4.0 * params.turning_radius);
    }

    auto run(const Pose& start) -> std::optional<std::vector<Pose>>
    {
      if (not std::isfinite(heuristic_.at(start))) { return std::nullopt; }
      if (goal_yaw_ and footprint_cost({ goal_.x, goal_.y, *goal_yaw_ }) >= inscribed) {
        return std::nullopt;
      }
      add_node(start, 0.0, -1, key_of(start));
      for (std::size_t expansions = 0; expansions < max_expansions and not queue_.empty(); ++expansions) {
        const auto [estimate, index] = queue_.top();
        queue_.pop();
        auto& node = nodes_[static_cast<std::size_t>(index)];
        if (node.closed) { continue; }
        if (node.goal) { return path_to(index); }
        node.closed = true;
        if (expansions % poses_between_cancel_checks == 0 and params_.cancelled and params_.cancelled()) {
          return std::nullopt;
        }
        if (expansions == params_.proof_after and not any_free_pose_) {
          if (goal_is_closed(start) or not may_reach_goal(start)) { return std::nullopt; }
        }
        expand(index);
      }
      return std::nullopt;
    }

  private:
    struct Node
    {
      Pose pose;
      double cost{};
      int parent{ -1 };
      bool closed{ false };
      bool goal{ false };
      std::vector<Pose> shot;// the poses from the parent to the goal, for a goal node
    };

    // Whether the cells leave a way from `start` to the goal, for a vehicle that turns freely in each cell. False
    // proves that no path exists. A path goes from cell to neighbor cell, through cells where the vehicle passes on some
    // heading. A path that starts where the vehicle does not pass may first cross any cell that is not lethal.
    [[nodiscard]] auto may_reach_goal(const Pose& start) const -> bool
    {
      const auto& geometry = map_.geometry();
      const auto start_cell = geometry.cell_at(start.x, start.y);
      const auto goal_cell = geometry.cell_at(goal_.x, goal_.y);
      if (not start_cell or not goal_cell) { return false; }
      if (not map_.holds(*start_cell) or not map_.holds(*goal_cell)) { return false; }
      TileGrid<char> reached{ geometry, false, map_.area_filter() };
      std::vector<Cell> order{ *goal_cell };
      reached[*goal_cell] = true;
      const auto spread = [&](double cost_limit) {
        for (std::size_t next = 0; next < order.size(); ++next) {
          for_each_neighbor(order[next], [&](Cell cell) {
            if (reached[cell] or not passes_below(cell, cost_limit)) { return; }
            reached[cell] = true;
            order.push_back(cell);
          });
        }
      };
      spread(inscribed);
      if (footprint_cost(start) >= inscribed) { spread(lethal); }
      return reached[*start_cell] != 0;
    }

    // Whether only a few poses lead into the goal, and none of them from outside: the turns that the vehicle can drive
    // do not bring it onto a heading that it holds there. The check drives the moves of the search back from the goal,
    // one pose for each cell and heading bin. A start that is itself off the poses that the search keeps to can be among
    // those that lead to the goal, so for such a start the check does not count.
    [[nodiscard]] auto goal_is_closed(const Pose& start) const -> bool
    {
      if (footprint_cost(start) >= inscribed) { return false; }
      std::vector<Pose> leading;
      std::unordered_set<std::uint64_t> found;
      const auto add = [&](const Pose& pose) {
        if (found.insert(key_of(pose)).second) { leading.push_back(pose); }
      };
      for (int bin = 0; bin < heading_bins; ++bin) {
        const Pose arrival{ goal_.x, goal_.y, wrapped(bin * heading_step) };
        const bool on_heading = not goal_yaw_ or std::abs(wrapped(arrival.yaw - *goal_yaw_)) <= heading_step;
        if (on_heading and footprint_cost(arrival) < inscribed) { add(arrival); }
      }
      const auto start_key = key_of(start);
      for (std::size_t next = 0; next < leading.size(); ++next) {
        if (leading.size() > open_goal_poses) { return false; }
        const auto pose = leading[next];
        for (const double side : { -1.0, 0.0, 1.0 }) {
          if (const auto before = driven_back(pose, side)) { add(*before); }
        }
      }
      return not found.contains(start_key);
    }

    // The pose from which a move of the search ends at `end`: straight on (side 0), or a turn to the left (1) or to the
    // right (-1). Empty when the vehicle does not pass on the way.
    [[nodiscard]] auto driven_back(const Pose& end, double side) const -> std::optional<Pose>
    {
      const double radius = params_.turning_radius;
      const bool pivots = side != 0.0 and radius <= 0.0;
      const int steps = pivots ? 1 : sub_steps(move_length_);
      Pose pose = end;
      for (int i = 1; i <= steps; ++i) {
        const double back = move_length_ * i / steps;
        if (pivots) {
          pose.yaw = wrapped(end.yaw - side * heading_step);
        } else if (side == 0.0) {
          pose.x = end.x - back * std::cos(end.yaw);
          pose.y = end.y - back * std::sin(end.yaw);
        } else {
          const double yaw = end.yaw - side * back / radius;
          pose = { end.x + side * radius * (std::sin(yaw) - std::sin(end.yaw)),
            end.y - side * radius * (std::cos(yaw) - std::cos(end.yaw)),
            wrapped(yaw) };
        }
        const auto cell = map_.geometry().cell_at(pose.x, pose.y);
        if (not cell or not map_.holds(*cell) or footprint_cost(pose) >= inscribed) { return std::nullopt; }
      }
      return pose;
    }

    // Calls `visit` with each of the up to eight cells around `cell` that are on the map.
    template<typename Visit> void for_each_neighbor(Cell cell, Visit visit) const
    {
      for (int dc = -1; dc <= 1; ++dc) {
        for (int dr = -1; dr <= 1; ++dr) {
          const Cell next{ .column = cell.column + dc, .row = cell.row + dr };
          if ((dc != 0 or dr != 0) and map_.holds(next)) { visit(next); }
        }
      }
    }

    // Whether the footprint cost in `cell` is below `limit` on some heading.
    [[nodiscard]] auto passes_below(Cell cell, double limit) const -> bool
    {
      const auto center = map_.geometry().center(cell);
      return std::ranges::any_of(std::views::iota(0, heading_bins), [&](int bin) {
        return footprint_cost({ center.x, center.y, wrapped(bin * heading_step) }) < limit;
      });
    }

    void expand(int index)
    {
      const auto pose = nodes_[static_cast<std::size_t>(index)].pose;
      const double cost = nodes_[static_cast<std::size_t>(index)].cost;
      for (const auto& move : moves_from(pose)) {
        const auto& end = move.poses.back();
        if (any_free_pose_ and footprint_cost(end) < inscribed) {
          add_goal(index, cost + move.cost, move.poses);
          continue;
        }
        if (not any_free_pose_ and at_goal(end)) {
          const Pose goal{ goal_.x, goal_.y, goal_yaw_.value_or(end.yaw) };
          add_goal(index, cost + move.cost + distance(end, goal_), { end, goal });
          continue;
        }
        const auto key = key_of(end);
        const double end_cost = cost + move.cost;
        const auto known = best_.find(key);
        if (known != best_.end() and nodes_[static_cast<std::size_t>(known->second)].cost <= end_cost) { continue; }
        add_node(end, end_cost, index, key);
      }
      if (not any_free_pose_ and shot_due(pose)) {
        if (auto shot = shot_from(pose)) { add_goal(index, cost + shot->cost, std::move(shot->poses)); }
      }
    }

    // A direct path onto the goal is tried from every shot_interval-th expansion within the shot distance, and from
    // every expansion near the goal.
    [[nodiscard]] auto shot_due(const Pose& pose) -> bool
    {
      const double to_goal = distance(pose, goal_);
      if (to_goal > shot_distance_) { return false; }
      ++expansions_in_range_;
      return to_goal <= 3.0 * move_length_ or expansions_in_range_ % shot_interval == 0;
    }

    // Within an eighth of a cell of the goal, and within a heading bin of the goal heading when there is one. Most
    // paths reach the goal by a shot instead.
    [[nodiscard]] auto at_goal(const Pose& pose) const -> bool
    {
      if (distance(pose, goal_) > 0.125 * map_.geometry().resolution) { return false; }
      return not goal_yaw_ or std::abs(wrapped(pose.yaw - *goal_yaw_)) <= heading_step;
    }

    [[nodiscard]] auto moves_from(const Pose& pose) const -> std::vector<Move>
    {
      std::vector<Move> moves;
      const auto keep = [&](std::optional<Move> move) {
        if (move) { moves.push_back(std::move(*move)); }
      };
      keep(straight(pose, move_length_));
      if (params_.turning_radius > 0.0) {
        keep(arc(pose, arc_angle_));
        keep(arc(pose, -arc_angle_));
      } else {
        keep(pivot(pose, heading_step));
        keep(pivot(pose, -heading_step));
      }
      return moves;
    }

    // The cost of the footprint at each pose along a move from `from`, over `length`. Empty when a pose is off the grid
    // or its footprint covers lethal ground, or a cell of the inscribed cost. A move that starts on cells of the
    // inscribed cost (near lethal ground, or in a zone that it may only leave) may stay on them until it is off them.
    [[nodiscard]] auto priced(const Pose& from, std::vector<Pose> poses, double length) const -> std::optional<Move>
    {
      double highest = 0.0;
      bool escaping = footprint_cost(from) >= inscribed;
      for (const auto& pose : poses) {
        if (const auto cell = map_.geometry().cell_at(pose.x, pose.y); not cell or not map_.holds(*cell)) {
          return std::nullopt;
        }
        const double cost = footprint_cost(pose);
        if (cost >= (escaping ? lethal : inscribed)) { return std::nullopt; }
        escaping = escaping and cost >= inscribed;
        highest = std::max(highest, cost);
      }
      return Move{ .poses = std::move(poses), .cost = length * cost_factor(highest, params_) };
    }

    // The footprint cost at the middle of the pose's cell, on the middle heading of its heading bin, computed once for
    // each cell and bin. It is at least inscribed where the vehicle does not hold that heading. It is within half a
    // cell diagonal and half a bin of the pose: well inside the inscribed margin that the search keeps from lethal
    // ground.
    [[nodiscard]] auto footprint_cost(const Pose& pose) const -> double
    {
      const auto key = key_of(pose);
      if (const auto known = footprint_costs_.find(key); known != footprint_costs_.end()) { return known->second; }
      const auto center = map_.geometry().center(*map_.geometry().cell_at(pose.x, pose.y));
      const double yaw = static_cast<double>(key % heading_bins) * heading_step;
      const Pose middle{ center.x, center.y, yaw };
      double cost = map_.footprint_cost(middle).value;
      if (params_.holds and not params_.holds(middle)) { cost = std::max(cost, static_cast<double>(inscribed)); }
      if (params_.forbids and params_.forbids(middle)) { cost = lethal; }
      footprint_costs_.emplace(key, cost);
      return cost;
    }

    [[nodiscard]] auto sub_steps(double length) const -> int
    {
      return std::max(1, static_cast<int>(std::ceil(length / sub_step_)));
    }

    [[nodiscard]] auto straight(const Pose& from, double length) const -> std::optional<Move>
    {
      std::vector<Pose> poses;
      const int steps = sub_steps(length);
      for (int i = 1; i <= steps; ++i) {
        const double along = length * i / steps;
        poses.push_back({ from.x + along * std::cos(from.yaw), from.y + along * std::sin(from.yaw), from.yaw });
      }
      return priced(from, std::move(poses), length);
    }

    // An arc at the turning radius through `angle` (positive to the left).
    [[nodiscard]] auto arc(const Pose& from, double angle) const -> std::optional<Move>
    {
      const double radius = params_.turning_radius;
      const double side = angle > 0.0 ? 1.0 : -1.0;
      const Point center{ from.x - side * radius * std::sin(from.yaw), from.y + side * radius * std::cos(from.yaw) };
      const double length = radius * std::abs(angle);
      std::vector<Pose> poses;
      const int steps = sub_steps(length);
      for (int i = 1; i <= steps; ++i) {
        const double yaw = from.yaw + angle * i / steps;
        poses.push_back(
          { center.x + side * radius * std::sin(yaw), center.y - side * radius * std::cos(yaw), wrapped(yaw) });
      }
      return priced(from, std::move(poses), length);
    }

    [[nodiscard]] auto pivot(const Pose& from, double angle) const -> std::optional<Move>
    {
      auto move = priced(from, { Pose{ from.x, from.y, wrapped(from.yaw + angle) } }, 0.0);
      if (move) { move->cost = pivot_cost * std::abs(angle); }
      return move;
    }

    // A direct path from `from` onto the goal. Empty when there is none or the footprint covers lethal ground on it.
    [[nodiscard]] auto shot_from(const Pose& from) const -> std::optional<Move>
    {
      if (not goal_yaw_) { return turn_and_line(from); }
      const Pose goal{ goal_.x, goal_.y, *goal_yaw_ };
      if (params_.turning_radius > 0.0) { return dubins(from, goal); }
      auto move = turn_and_line(from);
      if (not move) { return std::nullopt; }
      const double angle = wrapped(goal.yaw - move->poses.back().yaw);
      const auto last_turn = pivot(move->poses.back(), angle);
      if (not last_turn) { return std::nullopt; }
      move->poses.push_back(last_turn->poses.back());
      move->cost += last_turn->cost;
      return move;
    }

    // The shortest Dubins path from `from` to `goal` at the turning radius: three segments, each a left arc, a right
    // arc or a straight line. Of the six words, the shortest whose poses end on the goal and stay off lethal ground.
    [[nodiscard]] auto dubins(const Pose& from, const Pose& goal) const -> std::optional<Move>
    {
      auto words = dubins_words(from, goal, params_.turning_radius);
      std::ranges::sort(words, {}, word_length);
      for (const auto& word : words) {
        auto move = drive_word(from, word.kinds, word.lengths);
        if (not move) { continue; }
        const auto& end = move->poses.back();
        constexpr double end_tolerance = 1e-3;// [m] and [rad]
        const bool on_goal = distance(end, { goal.x, goal.y }) <= end_tolerance
                             and std::abs(wrapped(end.yaw - goal.yaw)) <= end_tolerance;
        if (not on_goal) {
          continue;
        }
        move->poses.back() = goal;
        return move;
      }
      return std::nullopt;
    }

    // The poses of three Dubins segments from `from`, priced. Empty when a pose covers lethal ground.
    [[nodiscard]] auto drive_word(const Pose& from,
      const std::array<char, 3>& kinds,
      const std::array<double, 3>& lengths) const -> std::optional<Move>
    {
      Move total{ .poses = {}, .cost = 0.0 };
      Pose pose = from;
      for (std::size_t i = 0; i < kinds.size(); ++i) {
        if (lengths[i] <= 0.0) { continue; }
        auto segment = kinds[i] == 'S' ? straight(pose, lengths[i] * params_.turning_radius)
                                       : arc(pose, kinds[i] == 'L' ? lengths[i] : -lengths[i]);
        if (not segment) { return std::nullopt; }
        pose = segment->poses.back();
        total.cost += segment->cost;
        std::ranges::move(segment->poses, std::back_inserter(total.poses));
      }
      if (total.poses.empty()) { return std::nullopt; }
      return total;
    }

    // A turn toward the goal (at the turning radius, or in place) and then a straight line onto it. Empty when the
    // goal is inside the turning circle or the footprint covers lethal ground on the way.
    [[nodiscard]] auto turn_and_line(const Pose& from) const -> std::optional<Move>
    {
      const auto bearing_from = [&](const Pose& pose) { return std::atan2(goal_.y - pose.y, goal_.x - pose.x); };
      Pose pose = from;
      double turn_cost = 0.0;
      std::vector<Pose> turn;
      const double side = wrapped(bearing_from(from) - from.yaw) >= 0.0 ? 1.0 : -1.0;
      if (params_.turning_radius > 0.0) {
        const double radius = params_.turning_radius;
        const Point center{ from.x - side * radius * std::sin(from.yaw), from.y + side * radius * std::cos(from.yaw) };
        if (std::hypot(goal_.x - center.x, goal_.y - center.y) < radius) { return std::nullopt; }
        const double step_angle = sub_step_ / radius;
        double turned = 0.0;
        while (std::abs(wrapped(bearing_from(pose) - pose.yaw)) > step_angle and turned < 2.0 * std::numbers::pi) {
          turned += step_angle;
          const double yaw = from.yaw + side * turned;
          pose = { center.x + side * radius * std::sin(yaw), center.y - side * radius * std::cos(yaw), wrapped(yaw) };
          turn.push_back(pose);
        }
        turn_cost = radius * turned;
      } else {
        const double angle = wrapped(bearing_from(from) - from.yaw);
        pose.yaw = wrapped(from.yaw + angle);
        turn.push_back(pose);
        turn_cost = pivot_cost * std::abs(angle);
      }
      const auto turned = priced(from, turn, turn_cost);
      if (not turned) { return std::nullopt; }
      const double yaw = bearing_from(pose);
      const double length = distance(pose, goal_);
      std::vector<Pose> line;
      const int steps = sub_steps(length);
      for (int i = 1; i <= steps; ++i) {
        const double along = length * i / steps;
        line.push_back({ pose.x + along * std::cos(yaw), pose.y + along * std::sin(yaw), yaw });
      }
      auto straight_on = priced(pose, std::move(line), length);
      if (not straight_on) { return std::nullopt; }
      Move move{ .poses = std::move(turned->poses), .cost = turned->cost + straight_on->cost };
      std::ranges::move(straight_on->poses, std::back_inserter(move.poses));
      return move;
    }

    [[nodiscard]] auto key_of(const Pose& pose) const -> std::uint64_t
    {
      const auto cell = map_.geometry().cell_at(pose.x, pose.y);
      const auto bin = static_cast<std::uint64_t>(
        (std::lround(wrapped(pose.yaw) / heading_step) % heading_bins + heading_bins) % heading_bins);
      return static_cast<std::uint64_t>(map_.geometry().index(*cell)) * heading_bins + bin;
    }

    void add_node(const Pose& pose, double cost, int parent, std::uint64_t key)
    {
      const auto index = static_cast<int>(nodes_.size());
      nodes_.push_back({ .pose = pose, .cost = cost, .parent = parent, .shot = {} });
      best_[key] = index;
      queue_.push({ cost + estimate(pose), index });
    }

    // The larger of the cell heuristic and, with a goal heading and a turning radius, the shortest Dubins length.
    [[nodiscard]] auto estimate(const Pose& pose) const -> double
    {
      const double cells = heuristic_.at(pose);
      if (not goal_yaw_ or params_.turning_radius <= 0.0) { return cells; }
      const auto words = dubins_words(pose, { goal_.x, goal_.y, *goal_yaw_ }, params_.turning_radius);
      if (words.empty()) { return cells; }
      return std::max(cells, params_.turning_radius * std::ranges::min(words | std::views::transform(word_length)));
    }

    void add_goal(int parent, double cost, std::vector<Pose> shot)
    {
      const auto index = static_cast<int>(nodes_.size());
      nodes_.push_back({ .pose = shot.back(), .cost = cost, .parent = parent, .goal = true, .shot = std::move(shot) });
      queue_.push({ cost, index });
    }

    [[nodiscard]] auto path_to(int goal) const -> std::vector<Pose>
    {
      const auto& goal_node = nodes_[static_cast<std::size_t>(goal)];
      std::vector<Pose> path;
      for (int index = goal_node.parent; index >= 0; index = nodes_[static_cast<std::size_t>(index)].parent) {
        path.push_back(nodes_[static_cast<std::size_t>(index)].pose);
      }
      std::ranges::reverse(path);
      std::ranges::copy(goal_node.shot, std::back_inserter(path));
      return path;
    }

    using Entry = std::pair<double, int>;
    static constexpr auto later = [](const Entry& a, const Entry& b) { return a.first > b.first; };

    const Costmap& map_;
    Point goal_;
    bool any_free_pose_;
    std::optional<double> goal_yaw_;
    SearchParams params_;
    CellHeuristic heuristic_;
    double sub_step_;
    double arc_angle_{};
    double move_length_{};
    double shot_distance_{};
    std::size_t expansions_in_range_{};
    std::vector<Node> nodes_;
    std::unordered_map<std::uint64_t, int> best_;
    mutable std::unordered_map<std::uint64_t, double> footprint_costs_;
    std::priority_queue<Entry, std::vector<Entry>, decltype(later)> queue_{ later };
  };
}// namespace

auto search_path(const Costmap& map, const Pose& start, Point goal, const SearchParams& params)
  -> std::optional<std::vector<Pose>>
{
  return HybridSearch{ map, goal, std::nullopt, params }.run(start);
}

auto search_path_to_pose(const Costmap& map, const Pose& start, const Pose& goal, const SearchParams& params)
  -> std::optional<std::vector<Pose>>
{
  return HybridSearch{ map, Point{ .x = goal.x, .y = goal.y }, goal.yaw, params }.run(start);
}

auto search_path_out(const Costmap& map, const Pose& start, const SearchParams& params)
  -> std::optional<std::vector<Pose>>
{
  return HybridSearch{ map, std::nullopt, std::nullopt, params }.run(start);
}

}// namespace costmap
