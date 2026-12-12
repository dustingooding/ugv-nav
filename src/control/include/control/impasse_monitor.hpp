#pragma once

#include <optional>

namespace control {

struct ImpasseMonitorParams
{
  double stall_time{ 5.0 };// [s] time without progress that makes a stall
  double stall_distance{ 0.5 };// [m] progress along the path that ends a stall
  double least_asked_speed{ 0.2 };// [m/s] the reference asks the vehicle to move at this speed or more
  double slide_growth{ 0.5 };// [m] growth of the cross-track error at the speed floor that makes a slide off

  auto operator==(const ImpasseMonitorParams&) const -> bool = default;
};

// What the closed loop measures in one control cycle, from local measurements only:
// - traveled: the distance along the path that the vehicle covered since the start [m], not wrapped on a closed path,
// - cross_track: the distance from the path [m],
// - asked_speed: the highest speed of the reference [m/s],
// - at_speed_floor: true when the recovery governor holds the reference at its speed floor,
// - grade: the rise per unit of run along the body, from the IMU attitude,
// - learned_grip: the grip that the controller learned [m/s²], when it learns one,
// - learned_resistance: the deceleration that the controller felt beyond its model [m/s²], zero or more,
// - route_goes_on: false when the vehicle is at the end of an open route. There it shows no stall and is not held.
struct ImpasseObservation
{
  double time{};
  double traveled{};
  double cross_track{};
  double asked_speed{};
  bool at_speed_floor{ false };
  double grade{};
  std::optional<double> learned_grip{};
  double learned_resistance{};
  bool route_goes_on{ true };
};

enum class ImpasseEvidenceKind { stall, slide_off, held };

// Evidence from the drive that the vehicle cannot make its route, where it occurred.
struct ImpasseEvidence
{
  ImpasseEvidenceKind kind{ ImpasseEvidenceKind::stall };
  double time{};
  double traveled{};
  double cross_track{};
  double grade{};
  std::optional<double> learned_grip{};
  double learned_resistance{};
};

// Watches the drive for evidence that the route cannot be made. It only reports. It does not change the drive.
// - A stall: the reference asks the vehicle to move, but it covers less than stall_distance along the path in
//   stall_time.
// - Held: the reference asks the vehicle to stand while its route goes on, and the vehicle covers less than
//   stall_distance in stall_time. The plan, not the drive, then keeps the vehicle where it is, for example because the
//   grip that the vehicle learned is less than the road load ahead.
// - A slide off: the recovery governor holds the reference at its speed floor, and the cross-track error still grows
//   by slide_growth past the least error since it reached the floor.
// Each stop gives at most one stall report and one held report. A stall or held episode needs stall_time of one kind,
// and progress of stall_distance ends the stop. Leaving the speed floor ends a slide episode.
class ImpasseMonitor
{
public:
  explicit ImpasseMonitor(const ImpasseMonitorParams& params) : params_{ params } {}

  auto observe(const ImpasseObservation& observation) -> std::optional<ImpasseEvidence>;
  void reset();

private:
  auto observe_stall(const ImpasseObservation& observation) -> std::optional<ImpasseEvidence>;
  auto observe_slide(const ImpasseObservation& observation) -> std::optional<ImpasseEvidence>;

  ImpasseMonitorParams params_;
  std::optional<ImpasseObservation> stall_anchor_;// where the vehicle last made progress, in this episode
  std::optional<ImpasseEvidenceKind> stall_kind_;// stall or held: what this episode watches for
  bool stall_reported_{ false };// in this stop
  bool held_reported_{ false };// in this stop
  std::optional<double> least_cross_track_;// at the speed floor
  bool slide_reported_{ false };
};

}// namespace control
