#include "control/ground_costmap.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <ranges>
#include <stdexcept>
#include <utility>

namespace control {

namespace {
  // The vehicle on a plane with the cell's gradient, grip and drag everywhere.
  auto on_cell(SpeedProfileParams vehicle, const costmap::GroundEstimate& ground) -> SpeedProfileParams
  {
    auto& capability = *vehicle.ground;
    capability.terrain = Terrain{};
    capability.terrain.grade_east = ground.grade_east.value;
    capability.terrain.grade_north = ground.grade_north.value;
    capability.surface = SurfaceField{};
    capability.surface.grip = ground.grip.value;
    capability.surface.drag = ground.drag.value;
    return vehicle;
  }

  // The heading of the passability check with that number.
  auto heading_point(int heading, const GroundCostParams& params) -> PathPoint
  {
    return { .yaw = 2.0 * std::numbers::pi * heading / params.headings };
  }

  // Whether the vehicle holds `point` at the crawl speed: it does not tip, the drive within the drive grip margin
  // carries it up, and the brakes hold it down.
  auto holds(const SpeedProfileParams& vehicle, const PathPoint& point, double crawl_speed) -> bool
  {
    const auto& ground = *vehicle.ground;
    const bool tips =
      ground.tipping and tips_over(*ground.tipping, ground.terrain.gradient(point.x, point.y), point.yaw).has_value();
    return not tips and available_acceleration(vehicle, point, crawl_speed, ground.drive_grip_margin) >= 0.0
           and available_deceleration(vehicle, point, crawl_speed) >= 0.0;
  }

  auto any_heading_holds(const SpeedProfileParams& on_ground, const GroundCostParams& params) -> bool
  {
    return std::ranges::any_of(std::views::iota(0, params.headings),
      [&](int heading) { return holds(on_ground, heading_point(heading, params), params.crawl_speed); });
  }

  // The body on `ground`, with the resistance that the vehicle learned.
  auto cell_body(const GroundCapability& capability, const costmap::GroundEstimate& ground) -> VehicleBody
  {
    auto body = with_surface(capability.body, { .grip = ground.grip.value, .drag = ground.drag.value });
    body.rolling_resistance += capability.learned_resistance / standard_gravity;
    return body;
  }

  // The share of its capability that the vehicle needs to hold the heading `yaw` on `ground` at the crawl speed: the
  // larger of the share of the drive grip margin of the grip (for the load along and the side slope across), and the
  // share of the drive or the brakes (for the load along). `body` is the one on that ground.
  auto capability_share(const GroundCapability& capability,
    const VehicleBody& body,
    const costmap::GroundEstimate& ground,
    double yaw,
    double crawl_speed) -> double
  {
    const double east = ground.grade_east.value;
    const double north = ground.grade_north.value;
    const auto slope_along = [&](double heading) { return east * std::cos(heading) + north * std::sin(heading); };
    const double along = slope_along(yaw);
    const double across = slope_along(yaw + std::numbers::pi / 2.0);
    const double load = road_load(body, crawl_speed, along);
    const double side_pull = standard_gravity * std::sin(std::atan(across));
    const double cos_pitch = 1.0 / std::sqrt(1.0 + east * east + north * north);
    const double surface_grip = body.traction_coefficient * standard_gravity * cos_pitch;
    const double grip = std::min(surface_grip, capability.grip_ceiling.value_or(surface_grip));
    const double grip_share = std::hypot(load, side_pull) / (capability.drive_grip_margin * grip);
    const auto limits = drive_limits(body, crawl_speed, along);
    const double drive = std::min(limits.max_drive, capability.limits.max_acceleration);
    const double brakes = std::min(limits.max_brake, capability.limits.max_deceleration);
    const double drive_share = load >= 0.0 ? load / drive : -load / brakes;
    return std::max(grip_share, drive_share);
  }

  // The capability share of the heading that needs the least.
  auto best_capability_share(const GroundCapability& capability,
    const VehicleBody& body,
    const costmap::GroundEstimate& ground,
    const GroundCostParams& params) -> double
  {
    double best = std::numeric_limits<double>::infinity();
    for (int heading = 0; heading < params.headings; ++heading) {
      const double yaw = heading_point(heading, params).yaw;
      best = std::min(best, capability_share(capability, body, ground, yaw, params.crawl_speed));
    }
    return best;
  }

  // The rolling resistance of `body` on the level over the drive limit there.
  auto resistance_share(const GroundCapability& capability, const VehicleBody& body, double crawl_speed) -> double
  {
    const double drive = std::min(drive_limits(body, crawl_speed, 0.0).max_drive, capability.limits.max_acceleration);
    return road_load(body, crawl_speed, 0.0) / drive;
  }

  auto least_confidence(const costmap::GroundEstimate& ground) -> double
  {
    return std::min({ ground.grade_east.confidence, ground.grade_north.confidence, ground.grip.confidence,
      ground.drag.confidence });
  }

  auto highest_confidence(const costmap::GroundEstimate& ground) -> double
  {
    return std::max({ ground.grade_east.confidence, ground.grade_north.confidence, ground.grip.confidence,
      ground.drag.confidence });
  }

  // The standard deviation that a confidence states (see costmap::LearnedGroundParams): `spread` at even odds.
  auto standard_deviation(double confidence, double spread) -> double
  {
    return spread * std::sqrt(1.0 / confidence - 1.0);
  }

  // The ground that the cost of a cell stands for: the estimates with the assumption for unknown ground as one more
  // source, each worse by `risk` standard deviations. The slope gets steeper in its own direction.
  auto considered_ground(const costmap::GroundEstimate& ground,
    const GroundCostParams& params,
    const costmap::LearnedGroundParams& spreads) -> costmap::GroundEstimate
  {
    const auto with_assumed = [&](const costmap::Estimate& known, double assumed) {
      const std::array sources{ known, costmap::Estimate{ .value = assumed, .confidence = params.unknown.confidence } };
      return costmap::fuse(sources);
    };
    costmap::GroundEstimate considered{ .grade_east = with_assumed(ground.grade_east, 0.0),
      .grade_north = with_assumed(ground.grade_north, 0.0),
      .grip = with_assumed(ground.grip, params.unknown.grip),
      .drag = with_assumed(ground.drag, params.unknown.drag) };
    if (params.risk <= 0.0) { return considered; }

    constexpr double least_grip = 0.01;// the cost of a cell needs some grip
    considered.grip.value = std::max(
      least_grip, considered.grip.value - params.risk * standard_deviation(considered.grip.confidence, spreads.grip_spread));
    considered.drag.value += params.risk * standard_deviation(considered.drag.confidence, spreads.drag_spread);
    const double slope = std::hypot(considered.grade_east.value, considered.grade_north.value);
    const double grade_confidence = std::min(considered.grade_east.confidence, considered.grade_north.confidence);
    const double steeper = slope + params.risk * standard_deviation(grade_confidence, params.grade_spread);
    if (slope > 0.0) {
      considered.grade_east.value *= steeper / slope;
      considered.grade_north.value *= steeper / slope;
    } else {
      considered.grade_east.value = steeper;
    }
    return considered;
  }

  auto considered_cost(const SpeedProfileParams& vehicle,
    const costmap::GroundEstimate& ground,
    const GroundCostParams& params,
    const costmap::LearnedGroundParams& spreads) -> double
  {
    return assess_ground(vehicle, considered_ground(ground, params, spreads), params).graded;
  }

  auto passable_cost(double graded) -> double
  {
    if (graded <= 0.0) { return costmap::free_space; }
    return std::max(1.0, graded * costmap::max_graded);
  }
}// namespace

auto terrain_source(Terrain terrain, double confidence) -> costmap::GroundSource
{
  // The source shares its field, so that copies of a ground map are cheap.
  return [terrain = std::make_shared<const Terrain>(std::move(terrain)), confidence](double x, double y) {
    const auto gradient = terrain->gradient(x, y);
    return costmap::GroundSample{ .grade_east = costmap::Estimate{ .value = gradient.east, .confidence = confidence },
      .grade_north = costmap::Estimate{ .value = gradient.north, .confidence = confidence } };
  };
}

auto surface_source(SurfaceField surface, double confidence) -> costmap::GroundSource
{
  return [surface = std::make_shared<const SurfaceField>(std::move(surface)), confidence](double x, double y) {
    const auto condition = surface->at(x, y);
    return costmap::GroundSample{ .grip = costmap::Estimate{ .value = condition.grip, .confidence = confidence },
      .drag = costmap::Estimate{ .value = condition.drag, .confidence = confidence } };
  };
}

auto assess_ground(const SpeedProfileParams& vehicle, const costmap::GroundEstimate& ground, const GroundCostParams& params)
  -> GroundAssessment
{
  if (not vehicle.ground) { throw std::invalid_argument("assess_ground needs the vehicle's ground capability"); }
  if (not any_heading_holds(on_cell(vehicle, ground), params)) { return { .lethal = true, .graded = 1.0 }; }

  const double slope_angle = std::atan(std::hypot(ground.grade_east.value, ground.grade_north.value));
  if (slope_angle >= params.very_steep_angle) { return { .lethal = false, .graded = 1.0 }; }
  const auto body = cell_body(*vehicle.ground, ground);
  const double best_share = best_capability_share(*vehicle.ground, body, ground, params);
  const auto& weights = params.weights;
  const double graded = weights.slope * slope_angle / params.very_steep_angle
                        + weights.capability * std::clamp(best_share, 0.0, 1.0)
                        + weights.grip * std::clamp(1.0 - ground.grip.value, 0.0, 1.0)
                        + weights.resistance * std::clamp(resistance_share(*vehicle.ground, body, params.crawl_speed), 0.0, 1.0);
  return { .lethal = false, .graded = std::min(1.0, graded) };
}

auto ground_cost_layer(std::shared_ptr<const costmap::GroundMap> map,
  SpeedProfileParams vehicle,
  GroundCostParams params,
  costmap::LearnedGroundParams spreads) -> costmap::CostLayer
{
  return [map = std::move(map), vehicle = std::move(vehicle), params, spreads](costmap::Point center) {
    const auto ground = map->at(center.x, center.y);
    const auto lethal_on = [&](const costmap::GroundEstimate& estimate) {
      return not any_heading_holds(on_cell(vehicle, estimate), params);
    };
    if (lethal_on(ground)) {
      const auto passable = map->for_passability(center.x, center.y);
      if (lethal_on(passable)) {
        return costmap::Estimate{ .value = costmap::lethal, .confidence = least_confidence(passable) };
      }
      return costmap::Estimate{ .value = costmap::max_graded, .confidence = highest_confidence(ground) };
    }
    return costmap::Estimate{ .value = passable_cost(considered_cost(vehicle, ground, params, spreads)),
      .confidence = highest_confidence(ground) };
  };
}

auto heading_surcharge(std::shared_ptr<const costmap::GroundMap> map,
  SpeedProfileParams vehicle,
  GroundCostParams params,
  costmap::LearnedGroundParams spreads) -> HeadingSurcharge
{
  return [map = std::move(map), vehicle = std::move(vehicle), params, spreads](const costmap::Pose& pose) {
    const auto ground = considered_ground(map->at(pose.x, pose.y), params, spreads);
    constexpr double level = 0.01;// [m/m] on less slope, all headings cost about the same
    if (std::hypot(ground.grade_east.value, ground.grade_north.value) < level) { return 0.0; }
    const auto& capability = *vehicle.ground;
    const auto body = cell_body(capability, ground);
    const auto share_of_cost = [](double share) { return std::clamp(share, 0.0, 1.0); };
    const double best = share_of_cost(best_capability_share(capability, body, ground, params));
    const double along = share_of_cost(capability_share(capability, body, ground, pose.yaw, params.crawl_speed));
    return costmap::max_graded * params.weights.capability * std::max(0.0, along - best);
  };
}

auto unknown_ground_cost(const SpeedProfileParams& vehicle,
  const GroundCostParams& params,
  const costmap::LearnedGroundParams& spreads) -> double
{
  return passable_cost(considered_cost(vehicle, costmap::GroundEstimate{}, params, spreads));
}

auto heading_check(SpeedProfileParams vehicle, double margin) -> std::function<bool(const costmap::Pose&)>
{
  if (not vehicle.ground) { return [](const costmap::Pose&) { return true; }; }
  const double share = 1.0 - margin;
  vehicle = on_passable_ground(std::move(vehicle));
  auto& ground = *vehicle.ground;
  ground.drive_grip_margin *= share;
  ground.grip_margin *= share;
  ground.limits.max_acceleration *= share;
  ground.limits.max_deceleration *= share;
  return [vehicle = std::move(vehicle)](const costmap::Pose& pose) {
    return holds(vehicle, { .x = pose.x, .y = pose.y, .yaw = pose.yaw }, GroundCostParams{}.crawl_speed);
  };
}

auto footprint_of(const Chassis& chassis) -> costmap::Footprint
{
  costmap::Footprint footprint;
  for (const auto& point : chassis.outline) { footprint.outline.push_back({ .x = point.x(), .y = point.y() }); }
  return footprint;
}

}// namespace control
