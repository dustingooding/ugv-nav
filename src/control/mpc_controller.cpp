#include "control/mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "control/disturbed_model.hpp"
#include "control/horizon_reference.hpp"
#include "control/thread_cpu_time.hpp"
#include "control/travel_frame.hpp"

namespace control {

namespace {
  constexpr int yaw_index = 2;
  constexpr int speed_index = 3;

  // The same prediction at `state`, but a change of the heading does not change the speed.
  // A turn across a slope lowers the grade ahead. Where the drive cannot hold the grade, the plan would thus turn away
  // from a commanded heading to keep its speed above zero. A heading command never trades its heading for speed: the
  // vehicle stands. The nominal trajectory still has the grade along its own heading.
  void keep_speed_from_heading(LinearizedDynamics& dynamics, const VehicleState& state)
  {
    dynamics.c[speed_index] += dynamics.A(speed_index, yaw_index) * state.yaw;
    dynamics.A(speed_index, yaw_index) = 0.0;
  }

  // The lateral force a_y = v ω − g_lat, linearized at `state`, with the yaw rate ω as a form of the same step.
  // Where the drive cannot hold the grade, the prediction goes below zero speed. The real vehicle then stands on its
  // brakes, so only the side slope loads its tires. With v ω at v < 0, a turn away from the heading would seem to take
  // the pull of the slope off the tires.
  auto lateral_force(const VehicleState& state, const StepForm& yaw_rate, double yaw_rate_here, double lateral_gravity)
    -> StepForm
  {
    if (state.speed < 0.0) { return { .constant = -lateral_gravity }; }
    StepForm force{ .state = state.speed * yaw_rate.state,
      .input = state.speed * yaw_rate.input,
      .constant = state.speed * (yaw_rate.constant - yaw_rate_here) - lateral_gravity };
    force.state[speed_index] += yaw_rate_here;
    return force;
  }

  // The step of the horizon at `state` and `input` of the nominal trajectory.
  template<MotionModel Model>
  auto linearize_step(const Model& model,
    const VehicleState& state,
    const ControlInput& input,
    double lateral_gravity,
    double step_dt) -> HorizonStep
  {
    const double yaw_rate_here = model.derivative(state, input)[yaw_index];
    const auto jacobians = model.jacobians(state, input);
    StepForm yaw_rate{ .state = jacobians.state.row(yaw_index).transpose(),
      .input = jacobians.input.row(yaw_index).transpose() };
    yaw_rate.constant = yaw_rate_here - yaw_rate.state.dot(to_vector(state)) - yaw_rate.input.dot(to_vector(input));
    return { .dynamics = linearize(model, state, input, step_dt),
      .lateral_force = lateral_force(state, yaw_rate, yaw_rate_here, lateral_gravity),
      .yaw_rate = yaw_rate,
      .nominal_acceleration = input.acceleration };
  }

  auto to_inputs(const Eigen::VectorXd& solution) -> std::vector<ControlInput>
  {
    std::vector<ControlInput> inputs;
    for (Eigen::Index first = 0; first < solution.size(); first += input_size) {
      inputs.push_back(to_input(solution.segment<input_size>(first)));
    }
    return inputs;
  }

  auto mirrored(MpcConfig config) -> MpcConfig
  {
    config.longitudinal = control::mirrored(config.longitudinal);
    if (config.axle_grip) { config.axle_grip = control::mirrored(std::move(*config.axle_grip)); }
    return config;
  }

  // A command with a value that is not finite is unknown: the plan then starts from no drive and no turn.
  auto known_command(const ControlInput& command) -> ControlInput { return is_finite(command) ? command : ControlInput{}; }
}// namespace

template<MotionModel Model>
MpcController<Model>::MpcController(Model model, MpcConfig config)
  : model_{ std::move(model) }, config_{ std::move(config) }
{}

template<MotionModel Model> void MpcController<Model>::reset() { forget_plan(); }

template<MotionModel Model> void MpcController<Model>::forget_plan()
{
  previous_inputs_.clear();
  qp_solver_.reset();
}

// Records what the checker finds in the answer of the solver.
template<MotionModel Model>
void MpcController<Model>::check_solution(const CondensedQp& problem, SolverDiagnostics& diagnostics)
{
  const double start_ms = thread_cpu_ms();
  const QpSolution solution{ .inputs = qp_solver_.inputs(),
    .slacks = qp_solver_.slacks(),
    .multipliers = qp_solver_.multipliers() };
  const auto result = qp_checker_.verify(problem, solution, config_.qp_check);
  qp_check_tally_.add(diagnostics.status, result);
  diagnostics.check = result;
  diagnostics.check_time_ms += thread_cpu_ms() - start_ms;
}

template<MotionModel Model> void MpcController<Model>::set_config(const MpcConfig& config)
{
  const bool dimensions_changed = config.horizon_steps != config_.horizon_steps or config.step_dt != config_.step_dt;
  config_ = direction_ == TravelDirection::reverse ? mirrored(config) : config;
  if (dimensions_changed) { reset(); }
}

template<MotionModel Model> void MpcController<Model>::set_travel_direction(TravelDirection direction)
{
  if (direction == direction_) { return; }
  direction_ = direction;
  config_ = mirrored(std::move(config_));
  forget_plan();
}

// Distance from the center to the faces of the friction polygon of the QP. The corners of the polygon are on the circle
// of the grip margin times the grip.
template<MotionModel Model> auto MpcController<Model>::friction_limit(double grip) const -> double
{
  constexpr double polygon_inradius = 0.9807852804032304;// cos(π/16)
  return config_.grip_margin * grip * polygon_inradius;
}

template<MotionModel Model> auto MpcController<Model>::clamp_to_limits(ControlInput input) const -> ControlInput
{
  return within_limits(input, config_.longitudinal, model_.turn_limits());
}

template<MotionModel Model>
auto MpcController<Model>::initial_nominal_inputs(const ControlRequest& request,
  const std::vector<ReferencePoint>& reference) const -> std::vector<ControlInput>
{
  if (std::cmp_equal(previous_inputs_.size(), config_.horizon_steps)) {
    return shift_inputs(previous_inputs_, request.elapsed / config_.step_dt);
  }
  const WithTurnResponse turned{ .model = model_, .response = request.ground.turn_response };
  std::vector<ControlInput> inputs;
  for (int k = 0; k < config_.horizon_steps; ++k) {
    const auto& point = reference[static_cast<std::size_t>(k)];
    inputs.push_back(
      clamp_to_limits({ .acceleration = 0.0, .turn = turned.feedforward_turn(point.curvature, point.speed) }));
  }
  return inputs;
}

template<MotionModel Model> auto MpcController<Model>::compute(const ControlRequest& request) -> ControllerOutput
{
  const double compute_start_ms = thread_cpu_ms();
  const auto coupled_limits = model_.coupled_limits();
  const auto turn_limits = model_.turn_limits();
  const auto measured = within_limits(request.estimate.state, config_.longitudinal);
  if (request.reference.tracking == TrackingMode::hold) { return hold(measured, request, compute_start_ms); }
  // Plan with the load and the turn response of the ground estimate: the dynamics predict them and the references feed
  // them forward.
  const auto& ground = request.ground;
  const double grip = ground.grip.value_or(std::numeric_limits<double>::infinity());
  const WithTurnResponse turned{ .model = model_, .response = ground.turn_response };
  const WithLongitudinalDisturbance predictor{ .model = turned, .deceleration = ground.resistance };
  // The turn weights weigh the yaw rate of the body, so they scale with the square of the turn response.
  auto weights = config_.weights;
  const double response_squared = ground.turn_response * ground.turn_response;
  weights.turn *= response_squared;
  weights.turn_rate *= response_squared;
  const auto previous_command = clamp_to_limits(known_command(request.previous_command));
  const auto reference = prepare_reference(request, predictor, config_);
  const double first_dt = request.elapsed > 0.0 ? std::min(request.elapsed, config_.step_dt) : config_.step_dt;

  const double lateral_gravity = request.imu ? request.imu->lateral_gravity : 0.0;

  auto nominal_inputs = initial_nominal_inputs(request, reference.points);
  SolverDiagnostics diagnostics{ .status = QpStatus::failed };
  bool solved_once = false;

  for (int iteration = 0; iteration < std::max(1, config_.sqp_iterations); ++iteration) {
    const auto nominal_states = rollout(predictor, measured, nominal_inputs, config_.step_dt);

    steps_.clear();
    for (std::size_t k = 0; k < nominal_inputs.size(); ++k) {
      steps_.push_back(linearize_step(predictor, nominal_states[k], nominal_inputs[k], lateral_gravity, config_.step_dt));
      if (reference.tracking == TrackingMode::heading_speed) {
        keep_speed_from_heading(steps_.back().dynamics, nominal_states[k]);
      }
    }
    const auto& problem = qp_.assemble({ .measured = measured,
      .steps = steps_,
      .reference = reference,
      .weights = weights,
      .longitudinal = config_.longitudinal,
      .turn = turn_limits,
      .coupled_limits = coupled_limits,
      .previous_command = previous_command,
      .previous_yaw_rate = predictor.derivative(measured, previous_command)[2],
      .first_dt = first_dt,
      .step_dt = config_.step_dt,
      .friction_limit = friction_limit(grip),
      .grip = grip,
      .axle_grip = config_.axle_grip ? &*config_.axle_grip : nullptr });

    const double solve_start_ms = thread_cpu_ms();
    const auto result = qp_solver_.solve(problem, config_.solver);
    diagnostics.solve_time_ms += thread_cpu_ms() - solve_start_ms;
    diagnostics.status = result.status;
    diagnostics.iterations += result.iterations;
    diagnostics.objective = result.objective;
    if (is_usable(result.status) and config_.qp_check.enabled) { check_solution(problem, diagnostics); }
    if (not is_usable(diagnostics)) {
      // The working set of a rejected solution is not a good start for the next solve.
      qp_solver_.reset();
      break;
    }

    solved_once = true;
    nominal_inputs = to_inputs(qp_solver_.inputs());
    for (auto& input : nominal_inputs) { input = clamp_to_limits(input); }
  }

  // Assembly time: all work of the controller in this cycle, except the QP solve, its check and the predicted rollout
  // below. The rollout is for visualization only. The real-time budget covers this quantity.
  diagnostics.assembly_time_ms =
    (thread_cpu_ms() - compute_start_ms) - diagnostics.solve_time_ms - diagnostics.check_time_ms;

  if (not solved_once) {
    // Fallback: brake gently with the safe turn input of the model. Clear the old warm start.
    forget_plan();
    const ControlInput fallback{ .acceleration = -0.5 * config_.longitudinal.max_deceleration,
      .turn = model_.fallback_turn(previous_command.turn) };
    const std::vector<ControlInput> fallback_inputs(static_cast<std::size_t>(config_.horizon_steps), fallback);
    auto states = rollout(predictor, measured, fallback_inputs, config_.step_dt);
    // The input that failed the solve can also spoil the prediction. The drive then gets the command with no plan.
    if (not std::ranges::all_of(states, [](const VehicleState& state) { return is_finite(state); })) { states.clear(); }
    return ControllerOutput{
      .command = fallback, .predicted_states = std::move(states), .predicted_inputs = {}, .diagnostics = diagnostics
    };
  }

  previous_inputs_ = nominal_inputs;
  return ControllerOutput{ .command = nominal_inputs.front(),
    .predicted_states = rollout(predictor, measured, nominal_inputs, config_.step_dt),
    .predicted_inputs = nominal_inputs,
    .diagnostics = diagnostics };
}

// A hold of the vehicle at rest: the full service brake, and the safe turn input of the model. Brakes hold a vehicle
// at rest in both directions as far as they can. A linear model of the speed cannot show that, so the hold solves no
// QP. The next plan starts cold.
template<MotionModel Model>
auto MpcController<Model>::hold(const VehicleState& measured, const ControlRequest& request, double compute_start_ms)
  -> ControllerOutput
{
  forget_plan();
  const ControlInput brake{ .acceleration = -config_.longitudinal.max_deceleration,
    .turn = model_.fallback_turn(clamp_to_limits(known_command(request.previous_command)).turn) };
  const SolverDiagnostics diagnostics{ .status = QpStatus::solved,
    .assembly_time_ms = thread_cpu_ms() - compute_start_ms };
  // The plan: the vehicle stands where it is, and its speed falls to rest at the full brake.
  std::vector<VehicleState> states(static_cast<std::size_t>(config_.horizon_steps) + 1, measured);
  for (std::size_t k = 1; k < states.size(); ++k) {
    const double braked = std::abs(measured.speed) - config_.longitudinal.max_deceleration * config_.step_dt * static_cast<double>(k);
    states[k].speed = std::copysign(std::max(0.0, braked), measured.speed);
  }
  return ControllerOutput{ .command = brake,
    .predicted_states = std::move(states),
    .predicted_inputs = std::vector<ControlInput>(static_cast<std::size_t>(config_.horizon_steps), brake),
    .diagnostics = diagnostics };
}

template class MpcController<AckermannModel>;
template class MpcController<SkidSteerModel>;
template class MpcController<TerrainAwareModel<AckermannModel>>;
template class MpcController<TerrainAwareModel<SkidSteerModel>>;

}// namespace control
