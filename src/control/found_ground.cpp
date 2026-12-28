#include "control/found_ground.hpp"

#include <cmath>

namespace control {

namespace {
  struct Shares
  {
    double better;
    double worse;
  };

  // `from`, moved toward the grip and the drag that `found` knows.
  auto moved_toward(const costmap::GroundSample& found, SurfaceCondition from, const Shares& shares) -> SurfaceCondition
  {
    if (found.grip) {
      const bool better = found.grip->value > from.grip;
      from.grip = std::lerp(from.grip, found.grip->value, better ? shares.better : shares.worse);
    }
    if (found.drag) {
      const bool better = found.drag->value < from.drag;
      from.drag = std::lerp(from.drag, found.drag->value, better ? shares.better : shares.worse);
    }
    return from;
  }
}// namespace

auto FoundGround::surface_at(double x, double y, const SurfaceCondition& stated) const -> Surface
{
  const auto place = from_map.apply({ x, y });
  const auto found = ground->found_at(place.x(), place.y());
  const auto sensed = moved_toward(found.sensed, stated, { .better = better_share, .worse = worse_share });
  return { .sensed = sensed,
    .with_learned =
      moved_toward(found.with_learned, sensed, { .better = better_learned_share, .worse = worse_share }) };
}

}// namespace control
