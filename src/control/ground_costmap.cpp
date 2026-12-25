#include "control/ground_costmap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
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

  auto heading_point(double yaw) -> PathPoint { return { .yaw = yaw }; }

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

  // The body on the cell's surface, with the resistance that the vehicle learned.
  auto cell_body(const GroundCapability& capability) -> VehicleBody
  {
    auto body = with_surface(capability.body, capability.surface.at(0.0, 0.0));
    body.rolling_resistance += capability.learned_resistance / standard_gravity;
    return body;
  }

  // The share of its capability that the vehicle needs to hold `point` at the crawl speed: the larger of the share of
  // the drive grip margin of the grip (for the load along and the side slope across), and the share of the drive or the
  // brakes (for the load along).
  auto capability_share(const SpeedProfileParams& vehicle, const PathPoint& point, double crawl_speed) -> double
  {
    const auto& capability = *vehicle.ground;
    const auto body = cell_body(capability);
    const double along = capability.terrain.slope_along(point.x, point.y, point.yaw);
    const double across = capability.terrain.slope_along(point.x, point.y, point.yaw + std::numbers::pi / 2.0);
    const double load = road_load(body, crawl_speed, along);
    const double side_pull = standard_gravity * std::sin(std::atan(across));
    const auto gradient = capability.terrain.gradient(point.x, point.y);
    const double cos_pitch = 1.0 / std::sqrt(1.0 + gradient.east * gradient.east + gradient.north * gradient.north);
    const double surface_grip = body.traction_coefficient * standard_gravity * cos_pitch;
    const double grip = std::min(surface_grip, capability.grip_ceiling.value_or(surface_grip));
    const double grip_share = std::hypot(load, side_pull) / (capability.drive_grip_margin * grip);
    const auto limits = drive_limits(body, crawl_speed, along);
    const double drive = std::min(limits.max_drive, capability.limits.max_acceleration);
    const double brakes = std::min(limits.max_brake, capability.limits.max_deceleration);
    const double drive_share = load >= 0.0 ? load / drive : -load / brakes;
    return std::max(grip_share, drive_share);
  }

  // The rolling resistance on the level over the drive limit there.
  auto resistance_share(const SpeedProfileParams& vehicle, double crawl_speed) -> double
  {
    const auto& capability = *vehicle.ground;
    const auto body = cell_body(capability);
    const double drive = std::min(drive_limits(body, crawl_speed, 0.0).max_drive, capability.limits.max_acceleration);
    return road_load(body, crawl_speed, 0.0) / drive;
  }

  auto least_confidence(const costmap::GroundEstimate& ground) -> double
  {
    return std::min({ ground.grade_east.confidence, ground.grade_north.confidence, ground.grip.confidence,
      ground.drag.confidence });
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
  const auto on_ground = on_cell(vehicle, ground);
  bool any_heading_holds = false;
  double best_share = std::numeric_limits<double>::infinity();
  for (int heading = 0; heading < params.headings; ++heading) {
    const auto point = heading_point(2.0 * std::numbers::pi * heading / params.headings);
    any_heading_holds = any_heading_holds or holds(on_ground, point, params.crawl_speed);
    best_share = std::min(best_share, capability_share(on_ground, point, params.crawl_speed));
  }
  if (not any_heading_holds) { return { .lethal = true, .graded = 1.0 }; }

  const double slope_angle = std::atan(std::hypot(ground.grade_east.value, ground.grade_north.value));
  if (slope_angle >= params.very_steep_angle) { return { .lethal = false, .graded = 1.0 }; }
  const auto& weights = params.weights;
  const double graded = weights.slope * slope_angle / params.very_steep_angle
                        + weights.capability * std::clamp(best_share, 0.0, 1.0)
                        + weights.grip * std::clamp(1.0 - ground.grip.value, 0.0, 1.0)
                        + weights.resistance * std::clamp(resistance_share(on_ground, params.crawl_speed), 0.0, 1.0);
  return { .lethal = false, .graded = std::min(1.0, graded) };
}

auto ground_cost_layer(std::shared_ptr<const costmap::GroundMap> map, SpeedProfileParams vehicle, GroundCostParams params)
  -> costmap::CostLayer
{
  return [map = std::move(map), vehicle = std::move(vehicle), params](costmap::Point center) {
    const auto ground = map->at(center.x, center.y);
    const auto assessment = assess_ground(vehicle, ground, params);
    if (assessment.lethal) {
      const auto passable = map->for_passability(center.x, center.y);
      if (assess_ground(vehicle, passable, params).lethal) {
        return costmap::Estimate{ .value = costmap::lethal, .confidence = least_confidence(passable) };
      }
    }
    return costmap::Estimate{ .value = passable_cost(assessment.graded),
      .confidence = least_confidence(ground) };
  };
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
