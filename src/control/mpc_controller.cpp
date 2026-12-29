#include "control/mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>
#include <vector>

#include "control/angles.hpp"
#include "control/disturbed_model.hpp"
#include "control/thread_cpu_time.hpp"

namespace control {

namespace {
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

  // Reference states, with the yaw unwrapped to agree with the vehicle heading, and the feedforward inputs.
  struct HorizonReference
  {
    std::vector<StateVector> states;
    std::vector<InputVector> inputs;
    // The part of the feedforward that the environment sets (road load, path curvature), not the speed plan. The rate
    // cost does not penalize changes in this part.
    std::vector<InputVector> imposed_inputs;
    std::vector<ReferencePoint> points;
    TrackingMode tracking{ TrackingMode::heading_speed };
  };

  // A heading command asks for a speed, but it has no plan that the vehicle can reach it. The speed of the reference
  // rises from the measured speed at most at the acceleration that the model can give along the commanded heading,
  // after the grade and the road load at each point. On a grade that the vehicle cannot climb, the reference speed is
  // zero. Thus the plan does not turn away from the commanded heading to gain speed.
  template<MotionModel Model>
  void limit_to_reachable_speed(std::vector<ReferencePoint>& points,
    const VehicleState& measured,
    const Model& model,
    double max_acceleration,
    double step_dt)
  {
    double reachable = std::max(0.0, measured.speed);
    points.front().speed = std::min(points.front().speed, reachable);
    for (std::size_t k = 1; k < points.size(); ++k) {
      const auto& previous = points[k - 1];
      const double load =
        model.feedforward_acceleration({ .x = previous.x, .y = previous.y, .yaw = previous.yaw, .speed = previous.speed }, 0.0);
      reachable = std::max(0.0, reachable + (max_acceleration - load) * step_dt);
      points[k].speed = std::min(points[k].speed, reachable);
    }
  }

  template<MotionModel Model>
  auto prepare_reference(const ControlRequest& request, const Model& model, const MpcConfig& config) -> HorizonReference
  {
    const int steps = config.horizon_steps;
    const auto& longitudinal = config.longitudinal;
    const auto turn = model.turn_limits();
    std::vector<ReferencePoint> points = request.reference.points;
    const auto& here = request.estimate.state;
    if (points.empty()) { points.push_back({ .x = here.x, .y = here.y, .yaw = here.yaw }); }
    points.resize(static_cast<std::size_t>(steps + 1), points.back());

    HorizonReference reference{ .states = {},
      .inputs = {},
      .imposed_inputs = {},
      .points = points,
      .tracking = request.reference.tracking };
    if (request.reference.tracking == TrackingMode::heading_speed) {
      limit_to_reachable_speed(points, request.estimate.state, model, longitudinal.max_acceleration, config.step_dt);
    }

    double previous_yaw = request.estimate.state.yaw;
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
    // a_y ≈ state_gradient · z_k + input_gradient · u_k + offset
    StateVector state_gradient = state.speed * yaw_state_gradient;
    state_gradient[speed_index] += yaw_rate;
    const InputVector input_gradient = state.speed * yaw_input_gradient;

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
    forces.lateral.constant = state.speed * yaw_rate - state_gradient.dot(to_vector(state))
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

  // A command with a value that is not finite is unknown: the plan then starts from no drive and no turn.
  auto known_command(const ControlInput& command) -> ControlInput { return is_finite(command) ? command : ControlInput{}; }

  template<MotionModel Model>
  auto rollout(const Model& model, const VehicleState& start, const std::vector<ControlInput>& inputs, double dt)
    -> std::vector<VehicleState>
  {
    std::vector<VehicleState> states{ start };
    for (const auto& input : inputs) { states.push_back(step(model, states.back(), input, dt)); }
    return states;
  }
}// namespace

template<MotionModel Model>
MpcController<Model>::MpcController(Model model, MpcConfig config)
  : model_{ std::move(model) }, config_{ std::move(config) }
{}

template<MotionModel Model> void MpcController<Model>::reset() { forget_plan(); }

template<MotionModel Model> void MpcController<Model>::forget_plan()
{
  previous_inputs_.clear();
  previous_solution_.reset();
  qp_solver_.reset();
}

template<MotionModel Model> void MpcController<Model>::set_config(const MpcConfig& config)
{
  const bool dimensions_changed = config.horizon_steps != config_.horizon_steps or config.step_dt != config_.step_dt;
  config_ = config;
  if (dimensions_changed) { reset(); }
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
  const HorizonLayout layout{ .steps = config_.horizon_steps, .has_coupled_slacks = not coupled_limits.empty() };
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

  auto nominal_inputs = initial_nominal_inputs(request, reference.points);
  SolverDiagnostics diagnostics{ .status = QpStatus::failed };
  bool solved_once = false;

  for (int iteration = 0; iteration < std::max(1, config_.sqp_iterations); ++iteration) {
    const auto nominal_states = rollout(predictor, measured, nominal_inputs, config_.step_dt);

    CostTerms cost{ .hessian = {}, .gradient = Eigen::VectorXd::Zero(layout.variable_count()) };
    add_tracking_cost(cost, layout, reference, weights);
    add_input_cost(cost, layout, reference, weights);
    add_rate_cost(cost, layout, reference, weights, to_vector(previous_command), first_dt, config_.step_dt);
    add_slack_cost(cost, layout, weights);

    ConstraintBuilder constraints;
    add_initial_state_constraint(constraints, layout, to_vector(measured));
    add_dynamics_constraints(constraints, layout, predictor, nominal_states, nominal_inputs, config_.step_dt);
    add_input_bounds(constraints, layout, config_.longitudinal, turn_limits);
    add_turn_rate_bounds(constraints, layout, turn_limits, previous_command.turn, first_dt, config_.step_dt);
    add_speed_bounds(constraints, layout, config_.longitudinal);
    add_coupled_limits(constraints, layout, coupled_limits);
    const FrictionSetting friction{ .limit = friction_limit(grip),
      .lateral_gravity = request.imu ? request.imu->lateral_gravity : 0.0,
      .previous_command = previous_command,
      .first_dt = first_dt,
      .step_dt = config_.step_dt,
      .axle_grip = config_.axle_grip ? &*config_.axle_grip : nullptr };
    add_friction_limit(constraints, layout, predictor, nominal_states, nominal_inputs, friction, grip);

    const QpProblem problem{ .hessian = cost.hessian.build(layout.variable_count(), layout.variable_count()),
      .gradient = cost.gradient,
      .constraints = constraints.matrix().build(constraints.row_count(), layout.variable_count()),
      .lower = constraints.lower(),
      .upper = constraints.upper() };

    const double solve_start_ms = thread_cpu_ms();
    const auto result = qp_solver_.solve(problem, config_.solver, previous_solution_);
    diagnostics.solve_time_ms += thread_cpu_ms() - solve_start_ms;// CPU time of the full solve (factorize + ADMM)
    diagnostics.status = result.status;
    diagnostics.iterations += result.iterations;
    diagnostics.setup_time_ms += result.setup_time_ms;// wall-clock factorization time that OSQP reports
    diagnostics.objective = result.objective;
    if (not is_usable(result.status)) { break; }

    solved_once = true;
    previous_solution_ = result.solution;
    nominal_inputs = extract_inputs(result.solution, layout);
    for (auto& input : nominal_inputs) { input = clamp_to_limits(input); }
  }

  // Assembly time: all work of the controller in this cycle, except the QP solve and the predicted rollout below. The
  // rollout is for visualization only. The real-time budget covers this quantity.
  diagnostics.assembly_time_ms = (thread_cpu_ms() - compute_start_ms) - diagnostics.solve_time_ms;

  if (not solved_once) {
    // Fallback: brake gently with the safe turn input of the model. Clear the old warm start.
    forget_plan();
    const ControlInput fallback{ .acceleration = -0.5 * config_.longitudinal.max_deceleration,
      .turn = model_.fallback_turn(previous_command.turn) };
    auto states =
      rollout(predictor, measured, std::vector<ControlInput>(static_cast<std::size_t>(layout.steps), fallback), config_.step_dt);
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
