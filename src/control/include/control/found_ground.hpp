#pragma once

#include <memory>

#include "control/frame_transform.hpp"
#include "control/surface.hpp"
#include "costmap/ground_map.hpp"

namespace control {

// The ground that the vehicle found: what it sensed or learned (see costmap::GroundMap::found_at). A speed plan reads it
// in the place of the ground that its map has.
// The ground map can change between two control cycles. So a plan that reads it is for one cycle only.
struct FoundGround
{
  std::shared_ptr<const costmap::GroundMap> ground;
  FrameTransform from_map{};// where `map` lies in the frame of `ground`
  // How much of the difference between the found ground and that of the map counts for each property: 0 for none of it, 1
  // for all of it.
  double better_share{ 1.0 };// where the vehicle sensed better ground
  // Where the vehicle learned better ground. The tires show only the least grip that the ground has, and noise makes that
  // too high: a plan that trusts it is too fast on ice.
  double better_learned_share{ 0.0 };
  double worse_share{ 1.0 };// where the vehicle sensed or learned worse ground

  struct Surface
  {
    SurfaceCondition sensed;// without what the vehicle learned
    SurfaceCondition with_learned;
  };
  // The surface at a point of `map` where the map has `stated`.
  [[nodiscard]] auto surface_at(double x, double y, const SurfaceCondition& stated) const -> Surface;

  auto operator==(const FoundGround&) const -> bool = default;
};

}// namespace control
