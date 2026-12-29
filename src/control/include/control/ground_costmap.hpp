#pragma once

#include <functional>
#include <memory>
#include <numbers>

#include "control/chassis.hpp"
#include "control/speed_profile.hpp"
#include "control/surface.hpp"
#include "control/terrain.hpp"
#include "costmap/costmap.hpp"
#include "costmap/ground_map.hpp"
#include "costmap/learned_ground.hpp"

namespace control {

// A source for the ground map: the gradient of `terrain`, with `confidence`.
auto terrain_source(Terrain terrain, double confidence) -> costmap::GroundSource;
// A source for the ground map: the grip and drag multipliers of `surface`, with `confidence`.
auto surface_source(SurfaceField surface, double confidence) -> costmap::GroundSource;

// The weights of the graded cost terms. Each term is 0 to 1:
// - slope: the slope angle over very_steep_angle,
// - capability: the share of the usable grip, drive or brakes that the best heading needs at a crawl,
// - grip: 1 − the grip multiplier,
// - resistance: the rolling resistance on the level over the drive limit.
// The graded cost is the weighted sum, at most 1.
struct GroundCostWeights
{
  double slope{ 0.3 };
  double capability{ 0.4 };
  double grip{ 0.2 };
  double resistance{ 0.1 };

  auto operator==(const GroundCostWeights&) const -> bool = default;
};

// Level ground that a vehicle assumes where no source knows the ground. It joins the fusion of each property as a source
// of low confidence, so any real source outweighs it.
struct UnknownGround
{
  double grip{ 0.55 };// wet ground
  double drag{ 1.0 };
  double confidence{ 0.1 };

  auto operator==(const UnknownGround&) const -> bool = default;
};

struct GroundCostParams
{
  GroundCostWeights weights{};
  int headings{ 16 };// the headings that the passability check tries, evenly spaced
  double crawl_speed{ 0.5 };// [m/s] the speed of the passability check, as in find_impasse
  // [rad] A slope at least this steep has the highest graded cost, for any vehicle.
  double very_steep_angle{ std::numbers::pi / 4.0 };
  UnknownGround unknown{};
  // How cautious the cost is on ground that is not certain. The cost is that of ground whose slope, grip and drag are
  // each this many standard deviations worse than their estimates. Zero: the cost of the estimates themselves.
  double risk{ 0.0 };
  // [rise over run] The standard deviation of a grade that gives even odds (confidence 0.5). Those of the grip and the
  // drag are in costmap::LearnedGroundParams.
  double grade_spread{ 0.05 };

  auto operator==(const GroundCostParams&) const -> bool = default;
};

// The cost of a cell of ground for one vehicle, before its confidence.
struct GroundAssessment
{
  bool lethal{};// no heading passes at a crawl
  double graded{};// 0 (free) to 1 (the most expensive passable ground)
};

// Judges a cell of `ground` (a plane with uniform grip and drag) for the vehicle of `vehicle.ground`. The cell is
// lethal when the vehicle cannot hold any heading at the crawl speed: on each heading it tips (with a tipping geometry),
// or the climb, the descent or the side slope takes more than the drive, the brakes or the drive grip margin allow
// (available_acceleration and available_deceleration, as find_impasse judges a stop).
auto assess_ground(const SpeedProfileParams& vehicle, const costmap::GroundEstimate& ground, const GroundCostParams& params)
  -> GroundAssessment;

// The cost layer of the ground for one vehicle. It reads `map` each time it is sampled.
// - A cell is lethal only when the ground that the vehicle did not learn makes it lethal (see
//   costmap::GroundMap::for_passability), with the least confidence of the properties of that ground. A cell that is
//   lethal from what the vehicle learned has the highest graded cost.
// - Each other cell has the cost of its estimated ground, with the assumption for unknown ground as a weak source, and
//   as much worse as `params.risk` says. A property that is not well known does not hide the others. The confidence of
//   the cell is that of its best known property.
auto ground_cost_layer(std::shared_ptr<const costmap::GroundMap> map,
  SpeedProfileParams vehicle,
  GroundCostParams params,
  costmap::LearnedGroundParams spreads = {}) -> costmap::CostLayer;

// How much more the ground at a pose of base_link costs on its heading than its cell says, in units of the costmap. A cell
// has the capability term of the best heading there: on a slope with mud that is the way down, where gravity carries the
// resistance. The ground of the pose is that of the cost layer.
using HeadingSurcharge = std::function<double(const costmap::Pose&)>;
auto heading_surcharge(std::shared_ptr<const costmap::GroundMap> map,
  SpeedProfileParams vehicle,
  GroundCostParams params,
  costmap::LearnedGroundParams spreads = {}) -> HeadingSurcharge;

// The cost of a cell whose ground no source knows (see UnknownGround).
auto unknown_ground_cost(const SpeedProfileParams& vehicle,
  const GroundCostParams& params,
  const costmap::LearnedGroundParams& spreads = {}) -> double;

// Whether the vehicle of `vehicle.ground` holds a pose of base_link on its heading, on the ground there at a crawl: it
// does not tip, and the climb, the descent and the side slope leave `margin` (0 to 1) of its grip, drive and brakes.
// The margin is for the distance that the vehicle drives off a planned pose. Every pose holds without a ground
// capability.
auto heading_check(SpeedProfileParams vehicle, double margin) -> std::function<bool(const costmap::Pose&)>;

// The costmap footprint of the chassis outline.
auto footprint_of(const Chassis& chassis) -> costmap::Footprint;

}// namespace control
