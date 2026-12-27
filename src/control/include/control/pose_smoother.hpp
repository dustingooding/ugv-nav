#pragma once

#include <optional>

#include <Eigen/Dense>

#include "control/state_estimate.hpp"

namespace control {

struct PoseSmootherParams
{
  double acceleration{ 0.5 };// [m/s²] the most that the vehicle needs to follow the offset as it runs out
  double turn_acceleration{ 0.5 };// [rad/s²] the most of the offset of the heading, which limits it at a low speed
  double largest_offset{ 5.0 };// [m] a larger offset does not run out: it ends at once
  double largest_turn{ 0.5 };// [rad] the same for the heading

  auto operator==(const PoseSmootherParams&) const -> bool = default;
};

// From the pose of the estimate to the smooth pose.
struct PoseOffset
{
  Eigen::Vector2d position{ Eigen::Vector2d::Zero() };// [m] east and north
  double yaw{};// [rad]

  [[nodiscard]] auto is_zero() const -> bool { return position.isZero(0.0) and yaw == 0.0; }
  [[nodiscard]] auto applied_to(VehicleState state) const -> VehicleState
  {
    state.x += position.x();
    state.y += position.y();
    state.yaw += yaw;
    return state;
  }
};

// Keeps the pose that the vehicle steers by free of steps. When the estimate steps in `map` (StateEstimate::odom_to_map
// changes), the vehicle has not moved. The smoother then gives the offset from the estimate back to where the vehicle
// was before the step, and the offset runs out along a smooth curve: a quintic, with no step in its rate and its
// acceleration. Thus the vehicle steers by a transform from `odom` to `map` that eases from the old one to the new one.
class PoseSmoother
{
public:
  explicit PoseSmoother(const PoseSmootherParams& params = {}) : params_{ params } {}

  // At the time of the estimate. Zero while no step runs out.
  auto update(const StateEstimate& estimate) -> PoseOffset;
  void reset();
  // An offset that runs out now keeps its curve.
  void set_params(const PoseSmootherParams& params) { params_ = params; }

private:
  // Of east, north and the heading.
  struct Motion
  {
    Eigen::Vector3d offset{ Eigen::Vector3d::Zero() };// [m, m, rad]
    Eigen::Vector3d rate{ Eigen::Vector3d::Zero() };// [per s]
    Eigen::Vector3d acceleration{ Eigen::Vector3d::Zero() };// [per s²]
  };
  struct Blend
  {
    Motion start;
    double started_at{};// [s]
    double duration{};// [s]

    [[nodiscard]] auto at(double time) const -> Motion;
  };

  // [s] That the offset of `motion` needs to run out for a vehicle at `speed` [m/s].
  [[nodiscard]] auto duration_of(const Motion& motion, double speed) const -> double;

  PoseSmootherParams params_;
  std::optional<Blend> blend_;
  std::optional<FrameTransform> last_transform_;
};

}// namespace control
