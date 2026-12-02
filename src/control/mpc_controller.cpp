#include "control/mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <numbers>
#include <utility>

#include "control/angles.hpp"
#include "control/disturbed_model.hpp"

namespace control {

namespace {
  // Per-thread CPU time in milliseconds: excludes time the thread was preempted, so it reflects the controller's own
  // compute cost rather than the host's scheduling jitter. This is the quantity the algorithmic real-time budget
  // bounds; physical deadline adherence additionally depends on the execution environment (core isolation, scheduling
  // policy).
  auto thread_cpu_ms() -> double
  {
    timespec now{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &now);
    return static_cast<double>(now.tv_sec) * 1e3 + static_cast<double>(now.tv_nsec) * 1e-6;
  }

  constexpr int turn_index = 1;
  constexpr int yaw_index = 2;
  constexpr int speed_index = 3;

  // Decision vector: [z_0..z_N, u_0..u_{N-1}, speed slacks for z_1..z_N, friction-limit slacks for
  // k = 0..N-1, coupled-limit slacks for k = 0..N-1]. Coupled-limit slacks exist only for models with coupled limits.
  struct HorizonLayout
  {
    int steps;
    bool has_coupled_slacks;

    [[nodiscard]] auto state_offset(int k) const -> int { return state_size * k; }
    [[nodiscard]] auto input_offset(int k) const -> int { return state_size * (steps + 1) + input_size * k; }
    // k = 1..N
    [[nodiscard]] auto speed_slack_offset(int k) const -> int { return input_offset(steps) + k - 1; }
    [[nodiscard]] auto friction_slack_offset(int k) const -> int { return input_offset(steps) + steps + k; }
    [[nodiscard]] auto coupled_slack_offset(int k) const -> int { return input_offset(steps) + 2 * steps + k; }
    [[nodiscard]] auto slack_count() const -> int { return steps * (has_coupled_slacks ? 3 : 2); }
    [[nodiscard]] auto variable_count() const -> int { return input_offset(steps) + slack_count(); }
  };

  class SparseBuilder
  {
  public:
    void add(int row, int col, double value) { triplets_.emplace_back(row, col, value); }

    template<typename Derived> void add_block(int row, int col, const Eigen::MatrixBase<Derived>& block)
    {
      for (int r = 0; r < block.rows(); ++r) {
        for (int c = 0; c < block.cols(); ++c) {
          if (block(r, c) != 0.0) { add(row + r, col + c, block(r, c)); }
        }
      }
    }

    [[nodiscard]] auto build(int rows, int cols) const -> Eigen::SparseMatrix<double>
    {
      Eigen::SparseMatrix<double> matrix(rows, cols);
      matrix.setFromTriplets(triplets_.begin(), triplets_.end());
      return matrix;
    }

  private:
    std::vector<Eigen::Triplet<double>> triplets_;
  };

  class ConstraintBuilder
  {
  public:
    // Appends a block of rows with the given bounds and returns the index of its first row.
    auto add_rows(const Eigen::VectorXd& lower, const Eigen::VectorXd& upper) -> int
    {
      const int first = row_count();
      lower_.insert(lower_.end(), lower.begin(), lower.end());
      upper_.insert(upper_.end(), upper.begin(), upper.end());
      return first;
    }

    auto add_row(double lower, double upper) -> int
    {
      return add_rows(Eigen::VectorXd::Constant(1, lower), Eigen::VectorXd::Constant(1, upper));
    }

    [[nodiscard]] auto matrix() -> SparseBuilder& { return matrix_; }
    [[nodiscard]] auto row_count() const -> int { return static_cast<int>(lower_.size()); }
    [[nodiscard]] auto lower() const -> Eigen::VectorXd
    {
      return Eigen::Map<const Eigen::VectorXd>(lower_.data(), row_count());
    }
    [[nodiscard]] auto upper() const -> Eigen::VectorXd
    {
      return Eigen::Map<const Eigen::VectorXd>(upper_.data(), row_count());
    }

  private:
    SparseBuilder matrix_;
    std::vector<double> lower_;
    std::vector<double> upper_;
  };

  // Reference states with yaw unwrapped to be continuous with the vehicle heading, plus feedforward inputs.
  struct HorizonReference
  {
    std::vector<StateVector> states;
    std::vector<InputVector> inputs;
    // The part of the feedforward imposed by the environment (road load, path curvature), not by the speed plan.
    // The rate cost does not penalize changes in it.
    std::vector<InputVector> imposed_inputs;
    std::vector<ReferencePoint> points;
    TrackingMode tracking{ TrackingMode::heading_speed };
  };

  template<MotionModel Model>
  auto prepare_reference(const ControlRequest& request, const Model& model, const MpcConfig& config) -> HorizonReference
  {
    const int steps = config.horizon_steps;
    const auto& longitudinal = config.longitudinal;
    const auto turn = model.turn_limits();
    std::vector<ReferencePoint> points = request.reference.points;
    if (points.empty()) { points.push_back({ .x = request.state.x, .y = request.state.y, .yaw = request.state.yaw }); }
    points.resize(static_cast<std::size_t>(steps + 1), points.back());

    HorizonReference reference{ .states = {},
      .inputs = {},
      .imposed_inputs = {},
      .points = points,
      .tracking = request.reference.tracking };
    double previous_yaw = request.state.yaw;
    for (const auto& point : points) {
      previous_yaw = unwrap_near(point.yaw, previous_yaw);
      reference.states.emplace_back(point.x, point.y, previous_yaw, point.speed);
    }
    for (int k = 0; k < steps; ++k) {
      const auto& point = points[static_cast<std::size_t>(k)];
      const double planned_acceleration =
        (points[static_cast<std::size_t>(k) + 1].speed - point.speed) / config.step_dt;
      const double acceleration = model.feedforward_acceleration(
        { .x = point.x, .y = point.y, .yaw = point.yaw, .speed = point.speed }, planned_acceleration);
      const double feedforward = model.feedforward_turn(point.curvature, point.speed);
      reference.inputs.emplace_back(
        std::clamp(acceleration, -longitudinal.max_deceleration, longitudinal.max_acceleration),
        std::clamp(feedforward, -turn.max_turn, turn.max_turn));
      reference.imposed_inputs.emplace_back(acceleration - planned_acceleration, feedforward);
    }
    return reference;
  }

  auto state_weight(const MpcWeights& weights, double reference_yaw, TrackingMode tracking) -> StateMatrix
  {
    StateMatrix weight = StateMatrix::Zero();
    if (tracking == TrackingMode::position) {
      const Eigen::Vector2d tangent{ std::cos(reference_yaw), std::sin(reference_yaw) };
      const Eigen::Vector2d normal{ -tangent.y(), tangent.x() };
      weight.topLeftCorner<2, 2>() =
        weights.longitudinal * tangent * tangent.transpose() + weights.lateral * normal * normal.transpose();
    }
    weight(2, 2) = weights.heading;
    weight(3, 3) = weights.speed;
    return weight;
  }

  struct CostTerms
  {
    SparseBuilder hessian;
    Eigen::VectorXd gradient;
  };

  void add_tracking_cost(CostTerms& cost,
    const HorizonLayout& layout,
    const HorizonReference& reference,
    const MpcWeights& weights)
  {
    for (int k = 1; k <= layout.steps; ++k) {
      const auto& target = reference.states[static_cast<std::size_t>(k)];
      const double factor = k == layout.steps ? weights.terminal_factor : 1.0;
      const StateMatrix weight = factor * state_weight(weights, target[2], reference.tracking);
      const int offset = layout.state_offset(k);
      cost.hessian.add_block(offset, offset, weight);
      cost.gradient.segment<state_size>(offset) -= weight * target;
    }
  }

  void add_input_cost(CostTerms& cost,
    const HorizonLayout& layout,
    const HorizonReference& reference,
    const MpcWeights& weights)
  {
    const Eigen::Matrix2d weight = Eigen::Vector2d{ weights.acceleration, weights.turn }.asDiagonal();
    for (int k = 0; k < layout.steps; ++k) {
      const int offset = layout.input_offset(k);
      cost.hessian.add_block(offset, offset, weight);
      cost.gradient.segment<input_size>(offset) -= weight * reference.inputs[static_cast<std::size_t>(k)];
    }
  }

  // Sum over k of ((Δu_k - Δv_k) / dt_k)' W ((Δu_k - Δv_k) / dt_k), with Δu_k = u_k - u_{k-1} (u_{-1} = previous
  // command) and Δv_k the change in the environment-imposed feedforward (road load, path curvature). Changes the
  // terrain or path force (easing off over a crest, steering into a bend) are not penalized as jerk; changes of the
  // speed plan and of the feedback correction still are.
  void add_rate_cost(CostTerms& cost,
    const HorizonLayout& layout,
    const HorizonReference& reference,
    const MpcWeights& weights,
    const InputVector& previous_command,
    double first_dt,
    double step_dt)
  {
    const Eigen::Vector2d rate_weights{ weights.acceleration_rate, weights.turn_rate };
    const Eigen::Matrix2d first_weight = (rate_weights / (first_dt * first_dt)).asDiagonal();
    const Eigen::Matrix2d weight = (rate_weights / (step_dt * step_dt)).asDiagonal();
    const auto& feedforward = reference.imposed_inputs;
    const auto planned_change = [&](int k) -> InputVector {
      return feedforward[static_cast<std::size_t>(k)] - feedforward[static_cast<std::size_t>(k - 1)];
    };

    // The first interval has no feedforward predecessor: extrapolate the planned rate over it.
    const InputVector first_change =
      layout.steps > 1 ? InputVector{ planned_change(1) * (first_dt / step_dt) } : InputVector{ InputVector::Zero() };
    const int first = layout.input_offset(0);
    cost.hessian.add_block(first, first, first_weight);
    cost.gradient.segment<input_size>(first) -= first_weight * (previous_command + first_change);

    for (int k = 1; k < layout.steps; ++k) {
      const int current = layout.input_offset(k);
      const int previous = layout.input_offset(k - 1);
      cost.hessian.add_block(current, current, weight);
      cost.hessian.add_block(previous, previous, weight);
      cost.hessian.add_block(current, previous, -weight);
      cost.hessian.add_block(previous, current, -weight);
      const InputVector change = planned_change(k);
      cost.gradient.segment<input_size>(current) -= weight * change;
      cost.gradient.segment<input_size>(previous) += weight * change;
    }
  }

  // Exact (L1) plus quadratic penalty on slack, so limits hold whenever they can be met.
  void add_slack_cost(CostTerms& cost, const HorizonLayout& layout, const MpcWeights& weights)
  {
    const int first = layout.input_offset(layout.steps);
    for (int slack = first; slack < first + layout.slack_count(); ++slack) {
      cost.hessian.add(slack, slack, weights.constraint_violation);
      cost.gradient[slack] += weights.constraint_violation;
    }
  }

  void add_initial_state_constraint(ConstraintBuilder& constraints,
    const HorizonLayout& layout,
    const StateVector& measured)
  {
    const int row = constraints.add_rows(measured, measured);
    constraints.matrix().add_block(row, layout.state_offset(0), StateMatrix::Identity());
  }

  // z_{k+1} - A_k z_k - B_k u_k = c_k, linearized along the nominal trajectory.
  template<MotionModel Model>
  void add_dynamics_constraints(ConstraintBuilder& constraints,
    const HorizonLayout& layout,
    const Model& model,
    const std::vector<VehicleState>& nominal_states,
    const std::vector<ControlInput>& nominal_inputs,
    double dt)
  {
    for (int k = 0; k < layout.steps; ++k) {
      const auto index = static_cast<std::size_t>(k);
      const auto linear = linearize(model, nominal_states[index], nominal_inputs[index], dt);
      const int row = constraints.add_rows(linear.c, linear.c);
      constraints.matrix().add_block(row, layout.state_offset(k + 1), StateMatrix::Identity());
      constraints.matrix().add_block(row, layout.state_offset(k), -linear.A);
      constraints.matrix().add_block(row, layout.input_offset(k), -linear.B);
    }
  }

  void add_input_bounds(ConstraintBuilder& constraints,
    const HorizonLayout& layout,
    const LongitudinalLimits& longitudinal,
    const TurnLimits& turn)
  {
    const Eigen::Vector2d lower{ -longitudinal.max_deceleration, -turn.max_turn };
    const Eigen::Vector2d upper{ longitudinal.max_acceleration, turn.max_turn };
    for (int k = 0; k < layout.steps; ++k) {
      const int row = constraints.add_rows(lower, upper);
      constraints.matrix().add_block(row, layout.input_offset(k), Eigen::Matrix2d::Identity());
    }
  }

  void add_turn_rate_bounds(ConstraintBuilder& constraints,
    const HorizonLayout& layout,
    const TurnLimits& turn,
    double previous_turn,
    double first_dt,
    double step_dt)
  {
    const double first_change = turn.max_turn_rate * first_dt;
    const int first = constraints.add_row(previous_turn - first_change, previous_turn + first_change);
    constraints.matrix().add(first, layout.input_offset(0) + turn_index, 1.0);

    const double change = turn.max_turn_rate * step_dt;
    for (int k = 1; k < layout.steps; ++k) {
      const int row = constraints.add_row(-change, change);
      constraints.matrix().add(row, layout.input_offset(k) + turn_index, 1.0);
      constraints.matrix().add(row, layout.input_offset(k - 1) + turn_index, -1.0);
    }
  }

  // Forward-only driving within the top speed. Feasible from any clamped initial speed because zero
  // acceleration is always admissible (jerk is penalized in the cost rather than hard-constrained).
  // 0 <= v_k <= v_max, softened by a slack: on a slope steeper than the drive or brakes can handle, the honest
  // prediction leaves this range (the real vehicle is then held by its brakes), and the QP must stay feasible.
  void add_speed_bounds(ConstraintBuilder& constraints, const HorizonLayout& layout, const LongitudinalLimits& limits)
  {
    for (int k = 1; k <= layout.steps; ++k) {
      const int speed = layout.state_offset(k) + speed_index;
      const int slack = layout.speed_slack_offset(k);

      const int lower_row = constraints.add_row(0.0, qp_infinity);
      constraints.matrix().add(lower_row, speed, 1.0);
      constraints.matrix().add(lower_row, slack, 1.0);

      const int upper_row = constraints.add_row(-qp_infinity, limits.max_speed);
      constraints.matrix().add(upper_row, speed, 1.0);
      constraints.matrix().add(upper_row, slack, -1.0);

      const int nonnegative = constraints.add_row(0.0, qp_infinity);
      constraints.matrix().add(nonnegative, slack, 1.0);
    }
  }

  // lower - s_k <= a v_k + b turn_k <= upper + s_k, with s_k >= 0 shared by all coupled limits at step k.
  void add_coupled_limits(ConstraintBuilder& constraints,
    const HorizonLayout& layout,
    const std::vector<CoupledLimit>& limits)
  {
    if (not layout.has_coupled_slacks) { return; }
    for (int k = 0; k < layout.steps; ++k) {
      const int speed = layout.state_offset(k) + speed_index;
      const int turn = layout.input_offset(k) + turn_index;
      const int slack = layout.coupled_slack_offset(k);
      for (const auto& limit : limits) {
        const int upper_row = constraints.add_row(-qp_infinity, limit.upper);
        constraints.matrix().add(upper_row, speed, limit.speed_coefficient);
        constraints.matrix().add(upper_row, turn, limit.turn_coefficient);
        constraints.matrix().add(upper_row, slack, -1.0);

        const int lower_row = constraints.add_row(limit.lower, qp_infinity);
        constraints.matrix().add(lower_row, speed, limit.speed_coefficient);
        constraints.matrix().add(lower_row, turn, limit.turn_coefficient);
        constraints.matrix().add(lower_row, slack, 1.0);
      }
      const int nonnegative = constraints.add_row(0.0, qp_infinity);
      constraints.matrix().add(nonnegative, slack, 1.0);
    }
  }

  // Drive a_x = u_k.acceleration and lateral tyre force a_y = v_k ω_k - g_lat (ω the model's yaw rate, linearized
  // along the nominal trajectory; g_lat the side slope's pull, held over the horizon) kept within a 16-sided polygon whose
  // faces lie `limit` from the centre (|a_x cos θ + a_y sin θ| <= limit, θ = 11.25° + k·22.5°), softened
  // by a slack s_k >= 0 shared by its rows. The rows are present even without a limit, so the QP structure does not
  // depend on it.
  template<MotionModel Model>
  void add_friction_limit(ConstraintBuilder& constraints,
    const HorizonLayout& layout,
    const Model& model,
    const std::vector<VehicleState>& nominal_states,
    const std::vector<ControlInput>& nominal_inputs,
    double lateral_gravity,
    double limit)
  {
    constexpr int acceleration_index = 0;
    for (int k = 0; k < layout.steps; ++k) {
      const auto index = static_cast<std::size_t>(k);
      const auto& state = nominal_states[index];
      const auto& input = nominal_inputs[index];
      const double yaw_rate = model.derivative(state, input)[2];
      const auto jacobians = model.jacobians(state, input);
      // a_y ≈ state_gradient · z_k + input_gradient · u_k + offset
      StateVector state_gradient = state.speed * jacobians.state.row(2).transpose();
      state_gradient[speed_index] += yaw_rate;
      const InputVector input_gradient = state.speed * jacobians.input.row(2).transpose();
      const double offset = state.speed * yaw_rate - state_gradient.dot(to_vector(state))
                            - input_gradient.dot(to_vector(input)) - lateral_gravity;

      const int slack = layout.friction_slack_offset(k);
      // lateral_sign · a_y + drive_sign · a_x within ±bound
      const auto add_band = [&](double lateral_sign, double drive_sign, double bound) {
        const double shift = lateral_sign * offset;
        const double upper = std::isfinite(bound) ? bound - shift : qp_infinity;
        const double lower = std::isfinite(bound) ? -bound - shift : -qp_infinity;
        const auto add_terms = [&](int row, double slack_sign) {
          for (int i = 0; i < state_size; ++i) {
            constraints.matrix().add(row, layout.state_offset(k) + i, lateral_sign * state_gradient[i]);
          }
          for (int i = 0; i < input_size; ++i) {
            const double drive = i == acceleration_index ? drive_sign : 0.0;
            constraints.matrix().add(row, layout.input_offset(k) + i, lateral_sign * input_gradient[i] + drive);
          }
          constraints.matrix().add(row, slack, slack_sign);
        };
        add_terms(constraints.add_row(-qp_infinity, upper), -1.0);
        add_terms(constraints.add_row(lower, qp_infinity), 1.0);
      };
      // Faces at 11.25° + k·22.5° from straight ahead: the corners lie on the circle straight ahead, behind and to either
      // side, so pure drive, braking and cornering may use the whole circle; combined they give up at most 2%. Fewer
      // faces cut in fast beside the corners: an octagon's left a climb across a side slope 5% short of the drive.
      constexpr int face_pairs = 8;
      for (int face = 0; face < face_pairs; ++face) {
        const double normal = (std::numbers::pi / face_pairs) * (face + 0.5);
        add_band(std::sin(normal), std::cos(normal), limit);
      }
      const int nonnegative = constraints.add_row(0.0, qp_infinity);
      constraints.matrix().add(nonnegative, slack, 1.0);
    }
  }

  auto shift_inputs(const std::vector<ControlInput>& inputs, double shift_steps) -> std::vector<ControlInput>
  {
    std::vector<ControlInput> shifted;
    const auto last = static_cast<double>(inputs.size() - 1);
    for (std::size_t k = 0; k < inputs.size(); ++k) {
      const double source = std::min(static_cast<double>(k) + shift_steps, last);
      const auto lower = static_cast<std::size_t>(source);
      const auto upper = std::min(lower + 1, inputs.size() - 1);
      const double t = source - static_cast<double>(lower);
      shifted.push_back({ .acceleration = (1 - t) * inputs[lower].acceleration + t * inputs[upper].acceleration,
        .turn = (1 - t) * inputs[lower].turn + t * inputs[upper].turn });
    }
    return shifted;
  }

  auto extract_inputs(const Eigen::VectorXd& solution, const HorizonLayout& layout) -> std::vector<ControlInput>
  {
    std::vector<ControlInput> inputs;
    for (int k = 0; k < layout.steps; ++k) {
      inputs.push_back(to_input(solution.segment<input_size>(layout.input_offset(k))));
    }
    return inputs;
  }

  template<MotionModel Model>
  auto rollout(const Model& model, const VehicleState& start, const std::vector<ControlInput>& inputs, double dt)
    -> std::vector<VehicleState>
  {
    std::vector<VehicleState> states{ start };
    for (const auto& input : inputs) { states.push_back(step(model, states.back(), input, dt)); }
    return states;
  }

  auto disturbance_bound(const LongitudinalLimits& limits) -> double
  {
    // A load beyond the whole drive-to-brake range cannot be acted on anyway.
    return limits.max_acceleration + limits.max_deceleration;
  }

  auto clamp_speed(VehicleState state, const LongitudinalLimits& limits) -> VehicleState
  {
    state.speed = std::clamp(state.speed, 0.0, limits.max_speed);
    return state;
  }
}// namespace

template<MotionModel Model>
MpcController<Model>::MpcController(Model model, MpcConfig config)
  : model_{ std::move(model) }, config_{ std::move(config) },
    disturbance_{ config_.disturbance_time_constant, disturbance_bound(config_.longitudinal) }, grip_{ config_.grip }
{}

template<MotionModel Model> void MpcController<Model>::reset()
{
  forget_plan();
  disturbance_.reset();
  grip_.reset();
  lateral_gravity_ = 0.0;
  last_measured_.reset();
}

template<MotionModel Model> void MpcController<Model>::forget_plan()
{
  previous_inputs_.clear();
  previous_solution_.reset();
  qp_solver_.reset();
}

template<MotionModel Model> void MpcController<Model>::set_config(const MpcConfig& config)
{
  const bool dimensions_changed = config.horizon_steps != config_.horizon_steps or config.step_dt != config_.step_dt;
  const bool estimator_changed = config.disturbance_time_constant != config_.disturbance_time_constant
                                 or disturbance_bound(config.longitudinal) != disturbance_bound(config_.longitudinal);
  const bool grip_changed = config.grip != config_.grip;
  config_ = config;
  if (grip_changed) { grip_ = GripEstimator{ config_.grip }; }
  if (estimator_changed) {
    disturbance_ = LongitudinalDisturbanceEstimator{ config_.disturbance_time_constant,
      disturbance_bound(config_.longitudinal) };
  }
  if (dimensions_changed) { reset(); }
}

// The speed the model predicted over the last interval (from the previous measurement, with the command that was
// applied) against the speed now measured: the gap is the load the model does not account for.
template<MotionModel Model>
void MpcController<Model>::observe(const VehicleState& measured, const ControlRequest& request)
{
  observe_grip(measured, request);
  // While the tyres slide, the grip explains what the drive fell short by: it is not learned as a load.
  if (last_measured_ and request.elapsed > 0.0 and not grip_.sliding()) {
    // The ground cannot transmit more drive or braking than its grip: predict with the command limited to it, so a
    // traction-limited command is not learned as a load.
    auto applied = clamp_to_limits(request.previous_command);
    applied.acceleration = std::clamp(applied.acceleration, -grip_.estimate(), grip_.estimate());
    const auto predicted = step(model_, *last_measured_, applied, request.elapsed);
    disturbance_.update(std::max(0.0, predicted.speed), measured.speed, request.elapsed);
  }
  last_measured_ = measured;
}

// Tyre force the cornering asks for (speed times the steered yaw rate, less the side slope's pull) against what the IMU
// measures the tyres delivered.
// A longitudinal shortfall cannot be told apart from a load or from the actuator's lag, so it is no slide by itself;
// the wheel-speed sensors and the steering (see tyres saturated) say when the tyres are at their grip, and the slip
// the wheel-speed sensors show while the tyres grip tells how near the grip the drive is. The drive that
// shares the friction circle is what the IMU measured plus the modelled and the learned road load, at most what was
// commanded.
template<MotionModel Model>
void MpcController<Model>::observe_grip(const VehicleState& measured, const ControlRequest& request)
{
  lateral_gravity_ = request.imu ? request.imu->lateral_gravity : 0.0;
  if (not request.imu or request.elapsed <= 0.0) { return; }
  const auto& imu = *request.imu;
  const auto command = clamp_to_limits(request.previous_command);
  const double nominal_rate = model_.derivative(measured, { .acceleration = 0.0, .turn = command.turn })[speed_index];
  const double tyre_drive = imu.longitudinal_acceleration - nominal_rate + disturbance_.estimate();
  const double drive =
    std::clamp(tyre_drive, std::min(0.0, command.acceleration), std::max(0.0, command.acceleration));
  const double steered_yaw_rate = demanded_yaw_rate(measured, request);
  // The tyres supply the cornering less what the side slope's gravity already provides.
  grip_.update({ .demanded = { .longitudinal = drive, .lateral = measured.speed * steered_yaw_rate - imu.lateral_gravity },
                 .delivered = { .longitudinal = drive, .lateral = imu.lateral_acceleration - imu.lateral_gravity },
                 .saturated = wheels_slipping(measured, request) or understeering(measured, request),
                 .slip = request.wheel_speed.transform([&](double wheel_speed) {
                   // The drive the wheels' torque applies, as measured, or failing that as inferred.
                   const auto drive_applied =
                     request.drive.value_or(DriveMeasurement{ .value = tyre_drive, .tolerance = config_.inferred_drive_tolerance });
                   // As tyres slip: over the faster of wheel and ground, the wheel's while driving, the ground's braking.
                   const double reference_speed = std::max({ measured.speed, wheel_speed, 1.0 });
                   return TyreSlip{ .ratio = (wheel_speed - measured.speed) / reference_speed,
                     .ratio_tolerance = config_.slip_ratio_tolerance + 2.0 * config_.speed_sensing_tolerance / reference_speed,
                     .drive = drive_applied.value,
                     .drive_tolerance = drive_applied.tolerance,
                     .normal_gravity = imu.normal_gravity };
                 }) },
    request.elapsed);
}

// Spinning or locked wheels mean the tyres are passing all the grip they have, whatever the IMU says was asked.
template<MotionModel Model>
auto MpcController<Model>::wheels_slipping(const VehicleState& measured, const ControlRequest& request) const -> bool
{
  if (not request.wheel_speed) { return false; }
  const double slip = std::abs(*request.wheel_speed - measured.speed);
  return slip > config_.wheel_slip_threshold + config_.wheel_slip_ratio_threshold * std::abs(measured.speed);
}

// The yaw rate the turn actuator asks for: an understeering slide turns the gyro only as far as the tyres carry, so
// the sensed steering, discounted by the kinematic model's own error, counts where it asks for more.
template<MotionModel Model>
auto MpcController<Model>::demanded_yaw_rate(const VehicleState& measured, const ControlRequest& request) const -> double
{
  const double gyro = request.imu->yaw_rate;
  if (not request.measured_turn) { return gyro; }
  const double steered = model_.derivative(measured, { .acceleration = 0.0, .turn = *request.measured_turn })[yaw_index];
  const double discounted = (1.0 - config_.steering_model_tolerance) * steered;
  return std::abs(discounted) > std::abs(gyro) ? discounted : gyro;
}

// The heading turns well short of what the steering asks: the tyres cannot carry the turn, however little cornering
// that is at low speed.
template<MotionModel Model>
auto MpcController<Model>::understeering(const VehicleState& measured, const ControlRequest& request) const -> bool
{
  if (not request.measured_turn or measured.speed < config_.understeer_min_speed) { return false; }
  const double steered = model_.derivative(measured, { .acceleration = 0.0, .turn = *request.measured_turn })[yaw_index];
  if (std::abs(steered) < config_.understeer_min_yaw_rate) { return false; }
  const double turned = request.imu->yaw_rate * (steered > 0.0 ? 1.0 : -1.0);
  return turned < (1.0 - config_.steering_model_tolerance) * std::abs(steered);
}

// Distance from the centre to the faces of the polygon the QP keeps drive and cornering within: its corners on the
// circle of the grip margin of the estimated grip.
template<MotionModel Model> auto MpcController<Model>::friction_limit() const -> double
{
  constexpr double polygon_inradius = 0.9807852804032304;// cos(π/16)
  return config_.grip_margin * grip_.estimate() * polygon_inradius;
}

template<MotionModel Model> auto MpcController<Model>::clamp_to_limits(ControlInput input) const -> ControlInput
{
  const auto& longitudinal = config_.longitudinal;
  const auto turn = model_.turn_limits();
  input.acceleration = std::clamp(input.acceleration, -longitudinal.max_deceleration, longitudinal.max_acceleration);
  input.turn = std::clamp(input.turn, -turn.max_turn, turn.max_turn);
  return input;
}

template<MotionModel Model>
auto MpcController<Model>::initial_nominal_inputs(const ControlRequest& request,
  const std::vector<ReferencePoint>& reference) const -> std::vector<ControlInput>
{
  if (std::cmp_equal(previous_inputs_.size(), config_.horizon_steps)) {
    return shift_inputs(previous_inputs_, request.elapsed / config_.step_dt);
  }
  std::vector<ControlInput> inputs;
  for (int k = 0; k < config_.horizon_steps; ++k) {
    const auto& point = reference[static_cast<std::size_t>(k)];
    inputs.push_back(
      clamp_to_limits({ .acceleration = 0.0, .turn = model_.feedforward_turn(point.curvature, point.speed) }));
  }
  return inputs;
}

template<MotionModel Model> auto MpcController<Model>::compute(const ControlRequest& request) -> ControllerOutput
{
  const double compute_start_ms = thread_cpu_ms();
  const auto coupled_limits = model_.coupled_limits();
  const HorizonLayout layout{ .steps = config_.horizon_steps, .has_coupled_slacks = not coupled_limits.empty() };
  const auto turn_limits = model_.turn_limits();
  const auto measured = clamp_speed(request.state, config_.longitudinal);
  observe(measured, request);
  // Plan with the load observed so far: predicted in the dynamics and fed forward in the acceleration reference.
  const WithLongitudinalDisturbance predictor{ .model = model_, .deceleration = disturbance_.estimate() };
  const auto previous_command = clamp_to_limits(request.previous_command);
  const auto reference = prepare_reference(request, predictor, config_);
  const double first_dt = request.elapsed > 0.0 ? std::min(request.elapsed, config_.step_dt) : config_.step_dt;

  auto nominal_inputs = initial_nominal_inputs(request, reference.points);
  SolverDiagnostics diagnostics{ .status = QpStatus::failed };
  bool solved_once = false;

  for (int iteration = 0; iteration < std::max(1, config_.sqp_iterations); ++iteration) {
    const auto nominal_states = rollout(predictor, measured, nominal_inputs, config_.step_dt);

    CostTerms cost{ .hessian = {}, .gradient = Eigen::VectorXd::Zero(layout.variable_count()) };
    add_tracking_cost(cost, layout, reference, config_.weights);
    add_input_cost(cost, layout, reference, config_.weights);
    add_rate_cost(cost, layout, reference, config_.weights, to_vector(previous_command), first_dt, config_.step_dt);
    add_slack_cost(cost, layout, config_.weights);

    ConstraintBuilder constraints;
    add_initial_state_constraint(constraints, layout, to_vector(measured));
    add_dynamics_constraints(constraints, layout, predictor, nominal_states, nominal_inputs, config_.step_dt);
    add_input_bounds(constraints, layout, config_.longitudinal, turn_limits);
    add_turn_rate_bounds(constraints, layout, turn_limits, previous_command.turn, first_dt, config_.step_dt);
    add_speed_bounds(constraints, layout, config_.longitudinal);
    add_coupled_limits(constraints, layout, coupled_limits);
    add_friction_limit(constraints, layout, predictor, nominal_states, nominal_inputs, lateral_gravity_, friction_limit());

    const QpProblem problem{ .hessian = cost.hessian.build(layout.variable_count(), layout.variable_count()),
      .gradient = cost.gradient,
      .constraints = constraints.matrix().build(constraints.row_count(), layout.variable_count()),
      .lower = constraints.lower(),
      .upper = constraints.upper() };

    const double solve_start_ms = thread_cpu_ms();
    const auto result = qp_solver_.solve(problem, config_.solver, previous_solution_);
    diagnostics.solve_time_ms += thread_cpu_ms() - solve_start_ms;// CPU time of the whole solve (factorize + ADMM)
    diagnostics.status = result.status;
    diagnostics.iterations += result.iterations;
    diagnostics.setup_time_ms += result.setup_time_ms;// OSQP's own (wall-clock) factorization time, for the breakdown
    diagnostics.objective = result.objective;
    if (not is_usable(result.status)) { break; }

    solved_once = true;
    previous_solution_ = result.solution;
    nominal_inputs = extract_inputs(result.solution, layout);
    for (auto& input : nominal_inputs) { input = clamp_to_limits(input); }
  }

  // Assembly = everything the controller did this cycle except the QP solve itself (and the viz-only predicted
  // rollout below, which a deployed controller would not run). This is the quantity the real-time budget covers.
  diagnostics.assembly_time_ms = (thread_cpu_ms() - compute_start_ms) - diagnostics.solve_time_ms;

  if (not solved_once) {
    // Safe fallback: brake gently with the model's safe turn input, and forget the stale warm start (but keep the
    // observed load, which is still true of the ground).
    forget_plan();
    const ControlInput fallback{ .acceleration = -0.5 * config_.longitudinal.max_deceleration,
      .turn = model_.fallback_turn(previous_command.turn) };
    return ControllerOutput{ .command = fallback,
      .predicted_states =
        rollout(predictor, measured, std::vector<ControlInput>(static_cast<std::size_t>(layout.steps), fallback), config_.step_dt),
      .predicted_inputs = {},
      .diagnostics = diagnostics };
  }

  previous_inputs_ = nominal_inputs;
  return ControllerOutput{ .command = nominal_inputs.front(),
    .predicted_states = rollout(predictor, measured, nominal_inputs, config_.step_dt),
    .predicted_inputs = nominal_inputs,
    .diagnostics = diagnostics };
}

template class MpcController<AckermannModel>;
template class MpcController<SkidSteerModel>;
template class MpcController<TerrainAwareModel<AckermannModel>>;
template class MpcController<TerrainAwareModel<SkidSteerModel>>;

}// namespace control
