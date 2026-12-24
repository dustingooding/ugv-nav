#pragma once

#include <optional>

#include <Eigen/Dense>

#include "control/state_estimate.hpp"

namespace control {

struct PoseSmootherParams
{
  double acceleration{ 0.5 };// [m/s²] the most that the vehicle needs to follow the offset as it runs out
  double largest_offset{ 5.0 };// [m] a larger offset does not run out: it ends at once
};

// Keeps the position that the vehicle steers by free of steps. When the position of the estimate steps
// (StateEstimate::position_steps), the vehicle has not moved. The smoother then gives the offset from the estimate back
// to where the vehicle was before the step, and the offset runs out along a smooth curve: a quintic, with no step in
// its rate and its acceleration.
class PoseSmoother
{
public:
  explicit PoseSmoother(const PoseSmootherParams& params = {}) : params_{ params } {}

  // [m] East and north, from the position of `estimate` to the smooth position, at the time of the estimate. Zero while
  // no step runs out.
  auto update(const StateEstimate& estimate) -> Eigen::Vector2d;
  void reset();
  void set_largest_offset(double offset) { params_.largest_offset = offset; }

private:
  struct Motion
  {
    Eigen::Vector2d offset{ Eigen::Vector2d::Zero() };// [m]
    Eigen::Vector2d rate{ Eigen::Vector2d::Zero() };// [m/s]
    Eigen::Vector2d acceleration{ Eigen::Vector2d::Zero() };// [m/s²]
  };
  struct Blend
  {
    Motion start;
    double started_at{};// [s]
    double duration{};// [s]

    [[nodiscard]] auto at(double time) const -> Motion;
  };

  PoseSmootherParams params_;
  std::optional<Blend> blend_;
  std::optional<Eigen::Vector2d> last_steps_;
};

}// namespace control
