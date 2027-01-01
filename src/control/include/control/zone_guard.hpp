#pragma once

#include <optional>
#include <vector>

#include "control/path.hpp"
#include "control/vehicle_state.hpp"
#include "costmap/zones.hpp"

namespace control {

// A zone ahead of the vehicle: where its outline first breaks the zone edge.
struct ZoneAhead
{
  double distance{};// [m] along the course (not wrapped), or ahead of the vehicle on a heading
  costmap::ZoneKind kind{};
};

// Checks the vehicle outline against the zones themselves, with no margin: where the vehicle is, on its course and on
// a commanded heading.
class ZoneGuard
{
public:
  // True when the zones or the footprint changed.
  auto set_zones(std::vector<costmap::Zone> zones, costmap::Footprint footprint) -> bool;
  // Turns the outline by 180° (see costmap::Footprint::turned). Check the course again after it.
  void turn_footprint() { footprint_ = footprint_.turned(); }
  // Finds the stretches of the course that break a zone. They depend only on the course and the zones, so a control
  // cycle only looks them up. Call it when the course or the zones change.
  void check_course(const Path& path);

  // The kind of the zone that the outline breaks at the vehicle's pose.
  [[nodiscard]] auto breach(const VehicleState& vehicle) const -> std::optional<costmap::ZoneKind>;
  // Whether the outline at `pose` comes closer than `margin` [m] to a zone.
  [[nodiscard]] auto is_near_zone(const costmap::Pose& pose, double margin) const -> bool;
  // The first stretch of the course that breaks a zone, from `progress`. A vehicle that is `leaving` a zone may drive
  // the stretch that it is on to its end. When that stretch does not end, it breaks the zone at `progress`.
  [[nodiscard]] auto on_course(double progress, bool leaving) const -> std::optional<ZoneAhead>;
  // The first place within `reach` [m] where a vehicle that turns onto `heading` breaks a zone. It turns at `radius`
  // [m], or in place when that is 0, and then drives straight on. A vehicle that is `leaving` a zone may drive on until
  // it is out. When that is not within `reach`, it breaks the zone at once.
  [[nodiscard]] auto on_heading(const VehicleState& vehicle, double heading, double radius, double reach, bool leaving) const
    -> std::optional<ZoneAhead>;

  // [m] How far the vehicle drives on `heading` before a full turn in place would take its outline into a zone, or
  // nearly. Empty when that is not within `reach`.
  [[nodiscard]] auto room_to_pivot(const VehicleState& vehicle, double heading, double reach) const
    -> std::optional<double>;

private:
  struct Stretch
  {
    double begin{};// [m] along the course
    double end{};
    costmap::ZoneKind kind{};
  };

  std::vector<costmap::Zone> zones_;
  costmap::Footprint footprint_;
  std::vector<Stretch> stretches_;
  double course_length_{};// [m]
  bool closed_{ false };
};

}// namespace control
