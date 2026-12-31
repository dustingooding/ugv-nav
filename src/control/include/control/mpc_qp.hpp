#pragma once

#include <span>
#include <vector>

#include "control/axle_grip.hpp"
#include "control/condensed_horizon.hpp"
#include "control/condensed_qp.hpp"
#include "control/horizon_reference.hpp"
#include "control/motion_model.hpp"
#include "control/mpc_config.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// One step of the horizon, linearized along the nominal trajectory.
struct HorizonStep
{
  LinearizedDynamics dynamics;
  // Across the body, a_y = v_k ω_k − g_lat: the tire force of the whole vehicle per unit mass, with ω the yaw rate of the
  // model and g_lat the pull of the side slope. Along the body, the tire force is the acceleration input.
  StepForm lateral_force;
  StepForm yaw_rate;// ω_k itself
  double nominal_acceleration{};
};

// What the QP of one control cycle needs. It refers to values of the caller.
struct MpcQpInput
{
  VehicleState measured;
  std::span<const HorizonStep> steps;
  const HorizonReference& reference;
  MpcWeights weights;
  LongitudinalLimits longitudinal;
  TurnLimits turn;
  std::span<const CoupledLimit> coupled_limits;
  ControlInput previous_command;
  double previous_yaw_rate{};// that of the measured state with the previous command
  double first_dt{};// the length of the first interval of the inputs: one control period
  double step_dt{};
  double friction_limit{};// [m/s²] from the center to the faces of the friction polygon of the whole vehicle
  double grip{};
  const AxleGripLayout* axle_grip{};// nullptr: one friction polygon for the whole vehicle
};

// Makes the condensed QP of the MPC: the inputs of the horizon, then the slacks of the soft limits.
// - The slacks: one for the speed range at each of the states 1..N, one for the friction at each step 0..N-1 and, for a
//   model with coupled limits, one for these at each step 0..N-1.
// - The forms: the speeds of the states 0..N, then the lateral force of each friction polygon.
// It allocates memory only when a size of the problem changes.
class MpcQp
{
public:
  auto assemble(const MpcQpInput& input) -> const CondensedQp&;
  // The QP that assemble() made last.
  [[nodiscard]] auto last() const -> const CondensedQp& { return qp_; }

private:
  void resize(const MpcQpInput& input);
  void predict(const MpcQpInput& input);
  void add_input_cost(const MpcQpInput& input);
  void add_rate_cost(const MpcQpInput& input);
  void add_input_bounds(const MpcQpInput& input);
  void add_turn_rate_limits(const MpcQpInput& input);
  void add_speed_range(const MpcQpInput& input);
  void add_coupled_limits(const MpcQpInput& input);
  void add_friction_limits(const MpcQpInput& input);

  struct FrictionPolygon;
  void add_friction_polygon(const FrictionPolygon& polygon);

  CondensedHorizon horizon_;
  CondensedQp qp_;
  std::vector<double> speed_constants_;
  HorizonForm speed_;
  HorizonForm lateral_force_;
  HorizonForm yaw_rate_;
  HorizonForm previous_yaw_rate_;
  HorizonForm axle_force_;
};

}// namespace control
