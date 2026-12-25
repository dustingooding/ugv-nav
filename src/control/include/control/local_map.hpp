#pragma once

#include <map>
#include <memory>
#include <span>
#include <string>

#include "control/ground_costmap.hpp"
#include "control/speed_profile.hpp"
#include "costmap/costmap.hpp"
#include "costmap/footprint.hpp"
#include "costmap/ground_map.hpp"
#include "costmap/learned_ground.hpp"

namespace control {

struct LocalMapParams
{
  double size{ 60.0 };// [m] the side of the square around the vehicle
  double resolution{ 0.5 };// [m] the side of a cell
  costmap::CostmapParams costmap{};
  GroundCostParams ground{};
  costmap::LearnedGroundParams learned{};
};

// The map of the ground around the vehicle, on the control side: a window of cells that moves with the vehicle, on the
// ground of `sources` and on what the vehicle learned of the ground itself. It shares nothing with the planner's map,
// which gets the same readings as messages.
// - The cells are those of a lattice that is fixed in `map`, so learned ground stays in its place when the window moves,
//   and shows again when the vehicle comes back.
// - Learned ground makes a cell expensive, not lethal (see ground_cost_layer).
// - The map forgets what it learned more than `memory` from the vehicle.
class LocalMap
{
public:
  static constexpr double memory{ 500.0 };// [m]

  LocalMap(const std::map<std::string, costmap::GroundSource>& sources,
    const SpeedProfileParams& vehicle,
    const costmap::Footprint& footprint,
    const LocalMapParams& params,
    costmap::Point place);

  // Puts readings onto the map, in the order in which the vehicle made them.
  void add_readings(std::span<const costmap::GroundReading> readings);

  // The window. The guidance moves it to the vehicle.
  [[nodiscard]] auto costmap() const -> const std::shared_ptr<costmap::Costmap>& { return costmap_; }
  [[nodiscard]] auto ground() const -> const costmap::GroundMap& { return *ground_; }

private:
  std::shared_ptr<costmap::GroundMap> ground_;
  std::shared_ptr<costmap::Costmap> costmap_;
  std::shared_ptr<costmap::LearnedGround> learned_;// a source of ground_
  costmap::Point trimmed_at_;// where the vehicle was when the map last forgot what is far
};

}// namespace control
