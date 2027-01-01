#pragma once

#include <memory>
#include <optional>
#include <span>

#include "control/drive_command.hpp"
#include "control/frame_transform.hpp"
#include "control/ground_costmap.hpp"
#include "control/speed_profile.hpp"
#include "costmap/costmap.hpp"
#include "costmap/footprint.hpp"
#include "costmap/ground_map.hpp"
#include "costmap/ground_snapshot.hpp"
#include "costmap/learned_ground.hpp"
#include "costmap/sensed_ground.hpp"

namespace control {

struct LocalMapParams
{
  double size{ 60.0 };// [m] the side of the square around the vehicle
  double resolution{ 0.5 };// [m] the side of a cell
  costmap::CostmapParams costmap{};
  GroundCostParams ground{};
  costmap::LearnedGroundParams learned{};
};

// How the vehicle senses the ground around it.
struct GroundSensing
{
  costmap::GroundMap sensor;// what the sensors measure of the ground at a point in `odom` within their range
  double range{ 45.0 };// [m]
};

// The map of the ground around the vehicle, on the control side: a window of cells that moves with the vehicle. It shares
// nothing with the planner's map, which gets the same readings as messages. Its ground comes from:
// - the last snapshot of the planner: the prior, and what the vehicle learned on earlier drives,
// - what the vehicle senses, in the place of the prior, for the cells that it saw (see costmap::SensedGround),
// - what the vehicle learned of the ground on this drive.
// Where none of them knows the ground, a cell has the unknown cost, and it is not lethal.
// - The cells are those of a lattice that is fixed in the frame `odom`, and so are its places: the window, the poses of
//   the readings and what the vehicle senses. The pose of the vehicle in `odom` never steps, so ground that the vehicle
//   sensed or learned stays in its place beside the vehicle when the position in `map` steps. The snapshot is in `map`
//   and moves over the lattice then.
// - Learned ground shows again when the vehicle comes back.
// - Learned ground makes a cell expensive, not lethal (see ground_cost_layer).
// - The map forgets what it learned more than `memory` from the vehicle.
class LocalMap
{
public:
  static constexpr double memory{ 500.0 };// [m]

  // The window is around `place`. Without `sensing`, the vehicle senses nothing ahead of it. With it, it senses from the
  // first move_to() on.
  LocalMap(std::optional<GroundSensing> sensing,
    const SpeedProfileParams& vehicle,
    const costmap::Footprint& footprint,
    const LocalMapParams& params,
    costmap::Point place);

  // Moves the window to the vehicle at `place` and senses the ground from there. `odom_to_map` is where `odom` lies in
  // `map` now.
  void move_to(costmap::Point place, const FrameTransform& odom_to_map);
  // The direction in which the vehicle travels from now on. The heading of a pose on the window is the direction of
  // travel, so the footprint of the window turns with it. A new map is for forward travel. What the map knows of the
  // ground stays, and so does the outline of its readings: their poses have the heading of the body.
  void set_travel_direction(TravelDirection direction);
  // The estimator starts again, with a new `odom`. When the one before did not lie on `map`, the map forgets the ground
  // that the vehicle sensed and learned, because its places in the new one are not known.
  void start_odom();
  // Takes a snapshot of the planner in the place of the one before.
  void take(std::shared_ptr<const costmap::GroundSnapshot> snapshot);
  // Puts readings onto the map, in the order in which the vehicle made them.
  void add_readings(std::span<const costmap::GroundReading> readings);

  // The window.
  [[nodiscard]] auto costmap() const -> const std::shared_ptr<costmap::Costmap>& { return costmap_; }
  [[nodiscard]] auto ground() const -> const costmap::GroundMap& { return *ground_; }
  // What this ground costs the vehicle on a heading, more than the cells of the window say.
  [[nodiscard]] auto heading_surcharge() const -> const HeadingSurcharge& { return heading_surcharge_; }
  // The same ground for a reader that keeps it. It changes as the vehicle drives.
  [[nodiscard]] auto shared_ground() const -> std::shared_ptr<const costmap::GroundMap> { return ground_; }

private:
  // Puts the ground of `snapshot`, for `odom` at `odom_to_map`, in the place of the one before.
  void use_snapshot(std::shared_ptr<const costmap::GroundSnapshot> snapshot, const FrameTransform& odom_to_map);

  std::shared_ptr<costmap::GroundMap> ground_;
  std::shared_ptr<costmap::Costmap> costmap_;
  HeadingSurcharge heading_surcharge_;
  std::shared_ptr<costmap::LearnedGround> learned_;// a source of ground_
  std::shared_ptr<costmap::SensedGround> sensed_;// a source of ground_, or null
  std::shared_ptr<const costmap::GroundSnapshot> snapshot_;// the last one of the planner, or null
  FrameTransform odom_to_map_{};
  TravelDirection direction_{ TravelDirection::forward };
  costmap::Point trimmed_at_;// where the vehicle was when the map last forgot what is far
};

}// namespace control
