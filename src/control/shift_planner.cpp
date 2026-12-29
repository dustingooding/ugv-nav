#include "control/shift_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include "control/ground_in_frame.hpp"

namespace control {

namespace {
  constexpr double on_path = 1e-6;// [m] a smaller offset is none

  auto lattice_for(const ShiftParams& params, const SpeedProfileParams& profile) -> ShiftLattice
  {
    constexpr double offset_steps = 25.0;// to each side
    const double for_comfort = profile.max_lateral_acceleration / (profile.cruise_speed * profile.cruise_speed);
    const double for_turns =
      profile.min_turning_radius > 0.0 ? 1.0 / profile.min_turning_radius : std::numeric_limits<double>::infinity();
    return ShiftLattice::within(
      params.bend_share * std::min(for_comfort, for_turns), params.steepest, params.most_offset / offset_steps);
  }

  // `shift` with the way back onto the path after its last station.
  auto with_way_back(PathShift shift) -> PathShift
  {
    if (shift.states.empty()) { return shift; }
    auto [offset, slope] = shift.states.back();
    constexpr int most_stations = 200;// more than any way back needs
    for (int i = 0; i < most_stations and (offset != 0 or slope != 0); ++i) {
      const int side = offset > 0 or (offset == 0 and slope > 0) ? 1 : -1;
      const int left = side * offset;// steps to the path
      const int toward = -side * slope;// slope toward the path
      // The steepest slope from which the vehicle still ends straight on the path.
      int next = std::min(toward + 1, shift.lattice.most_slope);
      while (next > std::max(0, toward - 1) and left - toward - next < next * next) { --next; }
      offset = side * (left - toward - next);
      slope = -side * next;
      shift.states.push_back({ .offset = offset, .slope = slope });
    }
    return shift;
  }

  // The way back onto the path from where `shift` has the vehicle at `distance`.
  auto going_back(const PathShift& shift, double distance) -> PathShift
  {
    const int next = shift.lattice.station_after(distance);
    if (next <= shift.first) {
      return with_way_back({ .lattice = shift.lattice, .first = shift.first, .states = { shift.states.front() } });
    }
    return with_way_back(
      { .lattice = shift.lattice, .first = next - 1, .states = { shift.state_at(next - 1), shift.state_at(next) } });
  }

  // How far to each side the vehicle can go on `course`.
  auto most_offset_on(const Course& course, const ShiftParams& params) -> double
  {
    return std::min(params.most_offset, course.most_offset().value_or(params.most_offset));
  }

  // The local map and the zones along a designated path, over the stretch ahead of the vehicle.
  class GroundBeside
  {
  public:
    GroundBeside(const ShiftSituation& situation, const ShiftParams& params, const ShiftLattice& lattice, double start)
      : situation_{ situation }, params_{ params }, lattice_{ lattice }, start_{ start }, end_{ find_end() },
        narrow_places_{ find_narrow_places() }
    {}

    // [m] The end of the stretch: where the vehicle on its path leaves the local map, or where lethal ground or a zone
    // blocks the path.
    [[nodiscard]] auto end() const -> double { return end_; }
    // Whether the path goes on past the end, over ground that the local map does not have.
    [[nodiscard]] auto goes_on() const -> bool { return goes_on_; }

    [[nodiscard]] auto cost(double distance, double offset) const -> std::optional<double>
    {
      const auto pose = pose_at(distance, offset);
      const auto in_odom = transformed(pose, situation_.map_to_odom);
      const auto ground = map().footprint_cost(in_odom);
      const double value = on_heading(ground.value, in_odom);
      if (std::abs(offset) < on_path) { return value; }
      const bool closed = map().called_lethal(in_odom) or ground.confidence < params_.least_confidence
                          or situation_.zones.is_near_zone(pose, situation_.zone_margin);
      return closed ? std::nullopt : std::optional{ value };
    }

    // At a required waypoint, the vehicle must be near the path, and at the end of the route on it. Before one past the
    // end of the stretch, it must be able to come back in time.
    [[nodiscard]] auto most_offset(double distance) const -> double
    {
      constexpr double near = 1.0;// [m]
      double most = most_offset_on(situation_.course, params_);
      for (const auto& [place, allowed] : narrow_places_) {
        if (std::abs(distance - place) <= near) { most = std::min(most, allowed); }
        if (place > end_) { most = std::min(most, allowed + way_back_within(place - near - distance)); }
      }
      return most;
    }

    // Whether the vehicle found worse ground on its path than its map has there.
    [[nodiscard]] auto is_worse_than_planned() const -> bool
    {
      auto on_map = situation_.course.profile();
      if (not on_map.ground or not situation_.found_ground) { return false; }
      auto found = *on_map.ground;
      found.found_ground = situation_.found_ground;
      found.found_ground->worse_share = 1.0;
      const double beside = 0.7 * map().footprint().inscribed_radius();// about where the wheels are
      constexpr double spacing = 1.0;// [m]
      for (double distance = start_; distance <= end_; distance += spacing) {
        for (const double offset : { -beside, 0.0, beside }) {
          const auto pose = pose_at(distance, offset);
          const PathPoint point{ .x = pose.x, .y = pose.y, .yaw = pose.yaw };
          const auto planned = surface_at(*on_map.ground, point);
          const auto known = surface_at(found, point);
          if (known.grip < planned.grip * (1.0 - params_.worse_than_planned)
              or known.drag > planned.drag * (1.0 + params_.worse_than_planned)) {
            return true;
          }
        }
      }
      return false;
    }

  private:
    [[nodiscard]] auto map() const -> const costmap::Costmap& { return *situation_.local_costmap; }

    // `cost` of the cells under the vehicle at `pose`, with what the heading adds.
    [[nodiscard]] auto on_heading(double cost, const costmap::Pose& pose) const -> double
    {
      const auto* surcharge = situation_.heading_surcharge;
      if (surcharge == nullptr or not *surcharge or cost >= costmap::max_graded) { return cost; }
      return std::min<double>(costmap::max_graded, cost + (*surcharge)(pose));
    }

    [[nodiscard]] auto pose_at(double distance, double offset) const -> costmap::Pose
    {
      const auto point = situation_.course.path().sample(distance);
      return { .x = point.x - offset * std::sin(point.yaw), .y = point.y + offset * std::cos(point.yaw), .yaw = point.yaw };
    }

    [[nodiscard]] auto find_end() -> double
    {
      constexpr double spacing = 0.5;// [m]
      const auto& path = situation_.course.path();
      const auto& geometry = map().geometry();
      const double reach = map().footprint().circumscribed_radius();
      const double last = path.is_closed() ? start_ + path.length() : path.length();
      double end = last;
      if (const auto zone = situation_.zones.on_course(situation_.progress, false)) {
        end = std::min(end, start_ + zone->distance - situation_.progress - situation_.zone_margin);
      }
      for (double distance = start_; distance < end; distance += spacing) {
        const auto pose = transformed(pose_at(distance, 0.0), situation_.map_to_odom);
        if (not geometry.cell_at(pose.x - reach, pose.y - reach) or not geometry.cell_at(pose.x + reach, pose.y + reach)) {
          goes_on_ = true;
          return distance - spacing;
        }
        if (map().footprint_cost(pose).value >= costmap::lethal) { return distance - situation_.zone_margin; }
      }
      return end;
    }

    struct NarrowPlace
    {
      double distance{};// [m] along the path, not wrapped
      double most_offset{};// [m]
    };

    // The required waypoints and the end of the route, from the vehicle on.
    [[nodiscard]] auto find_narrow_places() const -> std::vector<NarrowPlace>
    {
      const auto& course = situation_.course;
      const auto& path = course.path();
      const double at_waypoint = std::min(most_offset_on(course, params_), params_.waypoint_share * course.profile().turn_tolerance);
      std::vector<NarrowPlace> places;
      if (not path.is_closed()) { places.push_back({ .distance = path.length(), .most_offset = 0.0 }); }
      for (std::size_t i = 0; i < course.waypoints().size(); ++i) {
        if (course.waypoints()[i].kind != WaypointKind::required) { continue; }
        double ahead = course.waypoint_distances()[i] - situation_.progress;
        constexpr double behind = 1.0;// [m] a waypoint that the vehicle is passing still counts
        if (path.is_closed()) {
          ahead = std::remainder(ahead, path.length());
          if (ahead < -behind) { ahead += path.length(); }
        }
        places.push_back({ .distance = start_ + ahead, .most_offset = at_waypoint });
      }
      return places;
    }

    // [m] How far to the side the vehicle can go over `length` [m] of its path, from straight to straight. The shift
    // starts at a station and has whole steps, so two stations are for that.
    [[nodiscard]] auto way_back_within(double length) const -> double
    {
      const double usable = std::max(0.0, length - 2.0 * lattice_.station);
      const double steepest = lattice_.most_slope * lattice_.slope_step();
      const double bent = lattice_.curvature() * usable * usable / 4.0;
      const double reaches_steepest = 2.0 * steepest / lattice_.curvature();// [m]
      return usable <= reaches_steepest ? bent : steepest * (usable - 0.5 * reaches_steepest);
    }

    const ShiftSituation& situation_;
    const ShiftParams& params_;
    const ShiftLattice& lattice_;
    double start_;
    bool goes_on_{ false };
    double end_;
    std::vector<NarrowPlace> narrow_places_;
  };
}// namespace

void ShiftPlanner::set_params(const ShiftParams& params)
{
  if (params == params_) { return; }
  params_ = params;
  refresh();
}

void ShiftPlanner::reset()
{
  shift_ = {};
  followed_.reset();
  progress_ = 0.0;
  last_progress_.reset();
  refresh();
}

void ShiftPlanner::advance(const ShiftSituation& situation)
{
  const auto& path = situation.course.path();
  if (not last_progress_) {
    progress_ = situation.progress;
  } else {
    const double step = situation.progress - *last_progress_;
    progress_ += path.is_closed() ? std::remainder(step, path.length()) : step;
  }
  last_progress_ = situation.progress;
}

void ShiftPlanner::update(const ShiftSituation& situation)
{
  advance(situation);
  const bool shifts = params_.enabled and most_offset_on(situation.course, params_) > 0.0 and situation.local_costmap;
  if (not followed_ and not shifts) { return; }
  const bool due = not chosen_at_ or situation.time - *chosen_at_ >= params_.interval - 1e-9;
  if (not due) { return; }
  chosen_at_ = situation.time;
  if (not followed_) { shift_ = { .lattice = lattice_for(params_, situation.course.profile()) }; }
  auto next = shift_;
  if (not shifts) {
    next = going_back(shift_, progress_);
  } else if (situation.may_change) {
    next = next_shift(situation);
  }
  if (next.is_none()) {
    followed_.reset();
    return;
  }
  follow(next, situation);
}

auto ShiftPlanner::next_shift(const ShiftSituation& situation) const -> PathShift
{
  const GroundBeside ground{ situation, params_, shift_.lattice, progress_ };
  const double end = ground.end();
  if (end - progress_ < 2.0 * shift_.lattice.station) { return shift_; }
  if (not followed_ and not ground.is_worse_than_planned()) { return shift_; }

  auto profile = within_learned(situation.course.profile(), { .grip = situation.learned_grip });
  if (profile.ground) { profile.ground->found_ground = situation.found_ground; }
  const ShiftChecks checks{ .local_costmap = situation.local_costmap,
    .map_to_odom = situation.map_to_odom,
    .zones = &situation.zones,
    .zone_margin = situation.zone_margin,
    .profile = std::move(profile),
    .speed = situation.speed };
  const auto problem = [&](const PathShift& shift) {
    return problem_of(situation.course.path(), shift, progress_, end, checks);
  };
  // A vehicle that is too fast for a bend of the shift that it is on slows as well as it can. To go back would take one
  // more bend.
  const auto can_keep = [&](const PathShift& shift) {
    const auto found = problem(shift);
    return not found or found->kind == ShiftProblemKind::too_fast;
  };

  const auto best = choose_shift(shift_,
    { .cost = [&](double distance, double offset) { return ground.cost(distance, offset); },
      .most_offset = [&](double distance) { return ground.most_offset(distance); } },
    { .offset_price = params_.offset_price, .least_gain = params_.least_gain,
      .look_beyond = ground.goes_on() ? params_.look_beyond : 0.0 },
    progress_,
    end);
  if (best and not problem(*best)) { return *best; }
  // Without any way that fits, not even the present one, the vehicle goes back.
  if (not followed_ or (best and can_keep(shift_))) { return shift_; }
  const auto back = going_back(shift_, progress_);
  return can_keep(back) ? back : shift_;
}

void ShiftPlanner::follow(const PathShift& shift, const ShiftSituation& situation)
{
  const auto driven = with_way_back(shift);
  const auto& lattice = driven.lattice;
  const double begin = std::max(0.0, std::min(progress_, driven.first * lattice.station));
  const double back_on_path = (driven.first + static_cast<double>(driven.states.size())) * lattice.station;
  const double end = std::max(progress_ + situation.reach, back_on_path);
  auto path = ShiftedPath::along(situation.course.path(), driven, begin, end);
  if (not path) { return; }

  const auto& designated = situation.course;
  const double end_speed = designated.path().is_closed() or end < designated.path().length() ? designated.speed_at(end) : 0.0;
  auto course = Course::along(path->path(), designated.profile(), end_speed);
  auto zones = situation.zones;
  zones.check_course(course.path());
  shift_ = shift;
  followed_ = FollowedCourse{
    .path = std::move(*path), .course = std::move(course), .zones = std::move(zones), .shift = driven };
}

}// namespace control
