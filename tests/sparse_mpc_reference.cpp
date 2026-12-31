#include "sparse_mpc_reference.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>

#include <Eigen/Sparse>

#include "control/disturbed_model.hpp"
#include "control/horizon_reference.hpp"
#include "control/terrain_aware_model.hpp"
#include "control/turn_response.hpp"

namespace reference {

using namespace control;

namespace {
  constexpr double qp_infinity = osqp_infinity;
  constexpr int turn_index = 1;
  constexpr int speed_index = 3;

  // Decision vector: [z_0..z_N, u_0..u_{N-1}, speed slacks for z_1..z_N, friction-limit slacks for k = 0..N-1,
  // coupled-limit slacks for k = 0..N-1]. Only a model with coupled limits has coupled-limit slacks.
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
    // Adds a block of rows with the given bounds. Returns the index of its first row.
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

  // Sum over k of (dt_k / step_dt) ((Δu_k − Δv_k) / dt_k)' W ((Δu_k − Δv_k) / dt_k), where:
  // - Δu_k = u_k − u_{k-1}, and u_{-1} is the previous command.
  // - Δv_k is the change in the feedforward that the environment sets (road load, path curvature).
  // - dt_k / step_dt weights each interval by its length. The first interval is one control period long, the others
  //   step_dt.
  // Thus a change in terrain or path force (a crest, a bend) is not jerk. Changes of the speed plan and of the feedback
  // correction are jerk. The cost of a rate is the same at any control rate, and the first command lies on the ramp from
  // the previous command to the next one.
  void add_rate_cost(CostTerms& cost,
    const HorizonLayout& layout,
    const HorizonReference& reference,
    const MpcWeights& weights,
    const InputVector& previous_command,
    double first_dt,
    double step_dt)
  {
    const Eigen::Vector2d rate_weights{ weights.acceleration_rate, weights.turn_rate };
    const Eigen::Matrix2d first_weight = (rate_weights / (first_dt * step_dt)).asDiagonal();
    const Eigen::Matrix2d weight = (rate_weights / (step_dt * step_dt)).asDiagonal();
    const auto& feedforward = reference.imposed_inputs;
    const auto planned_change = [&](int k) -> InputVector {
      return feedforward[static_cast<std::size_t>(k)] - feedforward[static_cast<std::size_t>(k - 1)];
    };

    // The first interval has no feedforward before it. Extrapolate the planned rate over it.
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

  // Exact (L1) plus quadratic penalty on slack, so the limits hold when they can.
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

  // z_{k+1} − A_k z_k − B_k u_k = c_k, linearized along the nominal trajectory.
  template<MotionModel Model>
  void add_dynamics_constraints(ConstraintBuilder& constraints,
    const HorizonLayout& layout,
    const Model& model,
    const std::vector<VehicleState>& nominal_states,
    const std::vector<ControlInput>& nominal_inputs,
    double dt,
    TrackingMode tracking)
  {
    for (int k = 0; k < layout.steps; ++k) {
      const auto index = static_cast<std::size_t>(k);
      auto linear = linearize(model, nominal_states[index], nominal_inputs[index], dt);
      if (tracking == TrackingMode::heading_speed) {
        // For the plan, a turn does not change the grade.
        constexpr int yaw_index = 2;
        linear.c[speed_index] += linear.A(speed_index, yaw_index) * nominal_states[index].yaw;
        linear.A(speed_index, yaw_index) = 0.0;
      }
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

  // Forward driving only, within the top speed: 0 <= v_k <= v_max, with a slack.
  // - Zero acceleration is always allowed, so the bounds are feasible from any clamped initial speed. The cost
  //   penalizes jerk. No hard constraint limits it.
  // - On a slope that is too steep for the drive or the brakes, the prediction leaves this range. The real vehicle
  //   then stays on its brakes. The slack keeps the QP feasible.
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

  // lower − s_k <= a v_k + b turn_k <= upper + s_k, with one s_k >= 0 for all coupled limits at step k.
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

  // A linear expression in the QP variables: Σ coefficient · x[column] + constant.
  struct LinearForm
  {
    std::vector<std::pair<int, double>> terms;
    double constant{};

    void add(int column, double coefficient) { terms.emplace_back(column, coefficient); }

    friend auto operator*(double scale, LinearForm form) -> LinearForm
    {
      for (auto& term : form.terms) { term.second *= scale; }
      form.constant *= scale;
      return form;
    }

    friend auto operator+(LinearForm left, const LinearForm& right) -> LinearForm
    {
      left.terms.insert(left.terms.end(), right.terms.begin(), right.terms.end());
      left.constant += right.constant;
      return left;
    }

    friend auto operator-(const LinearForm& left, const LinearForm& right) -> LinearForm
    {
      return left + (-1.0) * right;
    }
  };

  auto constant_form(double value) -> LinearForm { return { .terms = {}, .constant = value }; }

  // A tire force (along and across the body) within a bound, by a 16-sided polygon: each face is at `bound` from the
  // center, |longitudinal cos θ + lateral sin θ| <= bound, θ = 11.25° + k·22.5°. The slack column softens all rows.
  // An infinite bound gives the same rows with no limit, so the QP structure stays the same.
  // Faces at 11.25° + k·22.5° from straight ahead put the corners on the circle straight ahead, behind and at the two
  // sides. Thus pure drive, pure braking and pure cornering can use the full circle. Combinations lose at most 2%.
  void add_friction_polygon(ConstraintBuilder& constraints,
    int slack,
    const LinearForm& longitudinal,
    const LinearForm& lateral,
    const LinearForm& bound)
  {
    const bool bounded = std::isfinite(bound.constant);
    const auto add_row = [&](const LinearForm& form, double lower, double upper, double slack_sign) {
      const int row = constraints.add_row(lower, upper);
      for (const auto& [column, coefficient] : form.terms) { constraints.matrix().add(row, column, coefficient); }
      constraints.matrix().add(row, slack, slack_sign);
    };
    constexpr int face_pairs = 8;
    for (int face = 0; face < face_pairs; ++face) {
      const double normal = (std::numbers::pi / face_pairs) * (face + 0.5);
      const LinearForm projection = std::cos(normal) * longitudinal + std::sin(normal) * lateral;
      if (not bounded) {
        add_row(projection, -qp_infinity, qp_infinity, -1.0);
        add_row(projection, -qp_infinity, qp_infinity, 1.0);
        continue;
      }
      // projection − bound − s <= 0 and projection + bound + s >= 0
      const LinearForm below = projection - bound;
      const LinearForm above = projection + bound;
      add_row(below, -qp_infinity, -below.constant, -1.0);
      add_row(above, -above.constant, qp_infinity, 1.0);
    }
  }

  // What the friction limits of one horizon need besides the QP layout.
  struct FrictionSetting
  {
    double limit{};// [m/s²] distance from the center to the faces of the polygon of the whole vehicle
    double lateral_gravity{};// cross-slope pull that the tires also hold
    ControlInput previous_command{};
    double first_dt{};
    double step_dt{};
    const AxleGripLayout* axle_grip{};
  };

  // The tire force of the whole vehicle at step k, linearized along the nominal trajectory:
  // - longitudinal a_x = u_k.acceleration (the drive),
  // - lateral a_y = v_k ω_k − g_lat, with ω the yaw rate of the model and g_lat the pull of the side slope,
  // - the yaw rate ω_k itself.
  struct StepForces
  {
    LinearForm longitudinal;
    LinearForm lateral;
    LinearForm yaw_rate;
  };

  template<MotionModel Model>
  auto step_forces(const HorizonLayout& layout,
    const Model& model,
    const VehicleState& state,
    const ControlInput& input,
    int k,
    double lateral_gravity) -> StepForces
  {
    constexpr int acceleration_index = 0;
    const double yaw_rate = model.derivative(state, input)[2];
    const auto jacobians = model.jacobians(state, input);
    const StateVector yaw_state_gradient = jacobians.state.row(2).transpose();
    const InputVector yaw_input_gradient = jacobians.input.row(2).transpose();
    // a_y ≈ state_gradient · z_k + input_gradient · u_k + offset. Below zero speed, the vehicle stands: a_y = 0.
    const bool stands = state.speed < 0.0;
    StateVector state_gradient = state.speed * yaw_state_gradient;
    state_gradient[speed_index] += yaw_rate;
    InputVector input_gradient = state.speed * yaw_input_gradient;
    if (stands) {
      state_gradient.setZero();
      input_gradient.setZero();
    }

    StepForces forces;
    forces.longitudinal.add(layout.input_offset(k) + acceleration_index, 1.0);
    for (int i = 0; i < state_size; ++i) {
      forces.lateral.add(layout.state_offset(k) + i, state_gradient[i]);
      forces.yaw_rate.add(layout.state_offset(k) + i, yaw_state_gradient[i]);
    }
    for (int i = 0; i < input_size; ++i) {
      forces.lateral.add(layout.input_offset(k) + i, input_gradient[i]);
      forces.yaw_rate.add(layout.input_offset(k) + i, yaw_input_gradient[i]);
    }
    forces.lateral.constant = (stands ? 0.0 : state.speed * yaw_rate) - state_gradient.dot(to_vector(state))
                              - input_gradient.dot(to_vector(input)) - lateral_gravity;
    forces.yaw_rate.constant =
      yaw_rate - yaw_state_gradient.dot(to_vector(state)) - yaw_input_gradient.dot(to_vector(input));
    return forces;
  }

  // The tire force of each axle (see axle_shares) within the limit times its share of the load.
  void add_axle_polygons(ConstraintBuilder& constraints,
    int slack,
    const StepForces& forces,
    const LinearForm& yaw_acceleration,
    const AxleShares& shares,
    double limit)
  {
    for (const auto& axle : shares.both()) {
      const LinearForm bound = std::isfinite(limit)
                                 ? limit * (constant_form(axle.load) + axle.load_transfer * forces.longitudinal)
                                 : constant_form(std::numeric_limits<double>::infinity());
      add_friction_polygon(constraints,
        slack,
        axle.longitudinal * forces.longitudinal,
        axle.lateral * forces.lateral + axle.yaw * yaw_acceleration,
        bound);
    }
  }

  // Keeps the tire forces within the grip at each step of the horizon: one polygon for the whole vehicle, or one for each
  // axle of a vehicle with an axle layout. One slack s_k >= 0 softens all rows of step k.
  template<MotionModel Model>
  void add_friction_limit(ConstraintBuilder& constraints,
    const HorizonLayout& layout,
    const Model& model,
    const std::vector<VehicleState>& nominal_states,
    const std::vector<ControlInput>& nominal_inputs,
    const FrictionSetting& setting,
    double grip)
  {
    // The yaw rate before step 0: the measured state with the previous command.
    LinearForm previous_yaw_rate = constant_form(model.derivative(nominal_states.front(), setting.previous_command)[2]);
    for (int k = 0; k < layout.steps; ++k) {
      const auto index = static_cast<std::size_t>(k);
      const int slack = layout.friction_slack_offset(k);
      const auto forces =
        step_forces(layout, model, nominal_states[index], nominal_inputs[index], k, setting.lateral_gravity);
      if (setting.axle_grip != nullptr) {
        const double dt = k == 0 ? setting.first_dt : setting.step_dt;
        const LinearForm yaw_acceleration = (1.0 / dt) * (forces.yaw_rate - previous_yaw_rate);
        const auto shares = axle_shares(*setting.axle_grip, nominal_inputs[index].acceleration, grip);
        add_axle_polygons(constraints, slack, forces, yaw_acceleration, shares, setting.limit);
      } else {
        add_friction_polygon(constraints, slack, forces.longitudinal, forces.lateral, constant_form(setting.limit));
      }
      previous_yaw_rate = forces.yaw_rate;
      const int nonnegative = constraints.add_row(0.0, qp_infinity);
      constraints.matrix().add(nonnegative, slack, 1.0);
    }
  }

  auto extract_inputs(const Eigen::VectorXd& solution, const HorizonLayout& layout) -> std::vector<ControlInput>
  {
    std::vector<ControlInput> inputs;
    for (int k = 0; k < layout.steps; ++k) {
      inputs.push_back(to_input(solution.segment<input_size>(layout.input_offset(k))));
    }
    return inputs;
  }

  auto friction_limit(const MpcConfig& config, double grip) -> double
  {
    return config.grip_margin * grip * std::cos(std::numbers::pi / 16.0);
  }

  // The feedforward turn of the reference, with no drive.
  template<MotionModel Model>
  auto cold_inputs(const Model& model, const MpcConfig& config, const std::vector<ReferencePoint>& points)
    -> std::vector<ControlInput>
  {
    std::vector<ControlInput> inputs;
    for (int k = 0; k < config.horizon_steps; ++k) {
      const auto& point = points[static_cast<std::size_t>(k)];
      inputs.push_back(within_limits(ControlInput{ .acceleration = 0.0, .turn = model.feedforward_turn(point.curvature, point.speed) },
        config.longitudinal,
        model.turn_limits()));
    }
    return inputs;
  }
}// namespace

template<MotionModel Model>
auto sparse_plan(const Model& model,
  const MpcConfig& config,
  const ControlRequest& request,
  const std::vector<ControlInput>& previous_plan) -> SparsePlan
{
  const auto coupled_limits = model.coupled_limits();
  const HorizonLayout layout{ .steps = config.horizon_steps, .has_coupled_slacks = not coupled_limits.empty() };
  const auto turn_limits = model.turn_limits();
  const auto measured = within_limits(request.estimate.state, config.longitudinal);
  const auto& ground = request.ground;
  const double grip = ground.grip.value_or(std::numeric_limits<double>::infinity());
  const WithTurnResponse turned{ .model = model, .response = ground.turn_response };
  const WithLongitudinalDisturbance predictor{ .model = turned, .deceleration = ground.resistance };
  auto weights = config.weights;
  weights.turn *= ground.turn_response * ground.turn_response;
  weights.turn_rate *= ground.turn_response * ground.turn_response;
  const auto previous_command = within_limits(request.previous_command, config.longitudinal, turn_limits);
  const auto reference = prepare_reference(request, predictor, config);
  const double first_dt = request.elapsed > 0.0 ? std::min(request.elapsed, config.step_dt) : config.step_dt;
  const auto nominal_inputs = previous_plan.empty() ? cold_inputs(turned, config, reference.points)
                                                    : shift_inputs(previous_plan, request.elapsed / config.step_dt);
  const auto nominal_states = rollout(predictor, measured, nominal_inputs, config.step_dt);

  CostTerms cost{ .hessian = {}, .gradient = Eigen::VectorXd::Zero(layout.variable_count()) };
  add_tracking_cost(cost, layout, reference, weights);
  add_input_cost(cost, layout, reference, weights);
  add_rate_cost(cost, layout, reference, weights, to_vector(previous_command), first_dt, config.step_dt);
  add_slack_cost(cost, layout, weights);

  ConstraintBuilder constraints;
  add_initial_state_constraint(constraints, layout, to_vector(measured));
  add_dynamics_constraints(
    constraints, layout, predictor, nominal_states, nominal_inputs, config.step_dt, reference.tracking);
  add_input_bounds(constraints, layout, config.longitudinal, turn_limits);
  add_turn_rate_bounds(constraints, layout, turn_limits, previous_command.turn, first_dt, config.step_dt);
  add_speed_bounds(constraints, layout, config.longitudinal);
  add_coupled_limits(constraints, layout, coupled_limits);
  const FrictionSetting friction{ .limit = friction_limit(config, grip),
    .lateral_gravity = request.imu ? request.imu->lateral_gravity : 0.0,
    .previous_command = previous_command,
    .first_dt = first_dt,
    .step_dt = config.step_dt,
    .axle_grip = config.axle_grip ? &*config.axle_grip : nullptr };
  add_friction_limit(constraints, layout, predictor, nominal_states, nominal_inputs, friction, grip);

  const SparseQp problem{ .hessian = cost.hessian.build(layout.variable_count(), layout.variable_count()),
    .gradient = cost.gradient,
    .constraints = constraints.matrix().build(constraints.row_count(), layout.variable_count()),
    .lower = constraints.lower(),
    .upper = constraints.upper() };
  const auto result = solve_with_osqp(problem);
  const auto slacks = result.solution.tail(layout.slack_count());
  return { .solved = result.solved, .inputs = extract_inputs(result.solution, layout), .largest_slack = slacks.maxCoeff() };
}

template auto sparse_plan(const AckermannModel&,
  const MpcConfig&,
  const ControlRequest&,
  const std::vector<ControlInput>&) -> SparsePlan;
template auto sparse_plan(const SkidSteerModel&,
  const MpcConfig&,
  const ControlRequest&,
  const std::vector<ControlInput>&) -> SparsePlan;
template auto sparse_plan(const TerrainAwareModel<AckermannModel>&,
  const MpcConfig&,
  const ControlRequest&,
  const std::vector<ControlInput>&) -> SparsePlan;
template auto sparse_plan(const TerrainAwareModel<SkidSteerModel>&,
  const MpcConfig&,
  const ControlRequest&,
  const std::vector<ControlInput>&) -> SparsePlan;

}// namespace reference
