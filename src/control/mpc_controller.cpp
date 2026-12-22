#include "control/mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <limits>
#include <numbers>
#include <utility>
#include <vector>

#include "control/angles.hpp"
#include "control/disturbed_model.hpp"

namespace control {

namespace {
  // CPU time of this thread in milliseconds. It excludes the time when the thread is preempted. Thus it shows the
  // compute cost of the controller, not the scheduling jitter of the host. The real-time budget limits this quantity.
  // The physical deadline also depends on the execution environment (core isolation, scheduling policy).
  auto thread_cpu_ms() -> double
  {
    timespec now{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &now);
    return static_cast<double>(now.tv_sec) * 1e3 + static_cast<double>(now.tv_nsec) * 1e-6;
  }

  constexpr int turn_index = 1;
  constexpr int yaw_index = 2;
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
    // A load larger than the full range from drive to brake has no effect on the command.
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
    disturbance_{ config_.disturbance_time_constant, disturbance_bound(config_.longitudinal) }, grip_{ config_.grip },
    turn_response_{ config_.turn_response }
{}

template<MotionModel Model> void MpcController<Model>::reset()
{
  forget_plan();
  disturbance_.reset();
  grip_.reset();
  turn_response_.reset();
  lateral_gravity_ = 0.0;
  disturbance_settled_ = 0.0;
  last_elapsed_ = 0.0;
  last_measured_.reset();
  wheel_speed_history_.reset();
  wheel_speed_.reset();
  last_slip_valid_at_.reset();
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
  const bool turn_response_changed = config.turn_response != config_.turn_response;
  config_ = config;
  if (grip_changed) { grip_ = GripEstimator{ config_.grip }; }
  if (turn_response_changed) { turn_response_ = TurnResponseEstimator{ config_.turn_response }; }
  if (estimator_changed) {
    disturbance_ = LongitudinalDisturbanceEstimator{ config_.disturbance_time_constant,
      disturbance_bound(config_.longitudinal) };
  }
  if (dimensions_changed) { reset(); }
}

// The load that the model does not include: the speed that the model predicted over the last interval, minus the
// measured speed. The prediction starts from the previous measurement and uses the applied drive:
// - a torque drive applies the command. The ground transmits no more drive or braking than its grip, so the prediction
//   uses the command limited to the grip. Thus the estimator does not learn a traction-limited command as a load.
// - a speed drive applies the force that holds its speed, whatever the load. With a drive sensor, the prediction uses
//   the drive that the sensor reads.
template<MotionModel Model>
void MpcController<Model>::observe(const VehicleState& measured, const ControlRequest& request)
{
  speed_deviation_ = std::sqrt(request.estimate.speed_variance);
  align_wheel_speed(request);
  observe_grip(measured, request);
  observe_turn(measured, request);
  // While the tires slide, the grip explains the missing drive. The estimator does not learn it as a load.
  if (last_measured_ and request.elapsed > 0.0 and not grip_.sliding()) {
    auto applied = clamp_to_limits(request.previous_command);
    applied.acceleration = config_.speed_driven and request.drive
                             ? request.drive->value
                             : std::clamp(applied.acceleration, -grip_.estimate(), grip_.estimate());
    const auto predicted = step(model_, *last_measured_, applied, request.elapsed);
    disturbance_.update(std::max(0.0, predicted.speed), measured.speed, request.elapsed);
    last_elapsed_ = request.elapsed;
    if (not at_rest(measured)) { disturbance_settled_ += request.elapsed; }
  } else if (grip_.sliding()) {
    disturbance_settled_ = 0.0;
  }
  last_measured_ = measured;
}

// The wheel speed at the time of the estimate, so that the slip compares two speeds of one time. The estimate can be
// older than the wheel speed by the sensing delay of its source.
template<MotionModel Model> void MpcController<Model>::align_wheel_speed(const ControlRequest& request)
{
  if (not request.wheel_speed) {
    wheel_speed_.reset();
    return;
  }
  wheel_speed_history_.add(*request.wheel_speed);
  wheel_speed_ = wheel_speed_history_.at(request.estimate.valid_at);
}

// The road load: the grade from the attitude, the speed noise through the estimator's filter, and the model's own load.
template<MotionModel Model> auto MpcController<Model>::resistance_reading() const -> std::optional<ResistanceReading>
{
  const double time_constant = config_.disturbance_time_constant;
  if (time_constant <= 0.0 or disturbance_settled_ < 3.0 * time_constant or last_elapsed_ <= 0.0) { return std::nullopt; }
  const double grade = standard_gravity * config_.grade_tolerance;
  const double speed =
    std::max(config_.speed_sensing_tolerance, speed_deviation_) / std::sqrt(last_elapsed_ * time_constant);
  return ResistanceReading{ .value = disturbance_.estimate(),
    .tolerance = std::sqrt(grade * grade + speed * speed + config_.resistance_model_tolerance * config_.resistance_model_tolerance) };
}

// The gyro yaw rate against the yaw rate that the measured turn actuator commands (see TurnResponseEstimator).
template<MotionModel Model>
void MpcController<Model>::observe_turn(const VehicleState& measured, const ControlRequest& request)
{
  if (not request.imu or not request.measured_turn) { return; }
  const double commanded =
    model_.derivative(measured, { .acceleration = 0.0, .turn = request.measured_turn->value })[yaw_index];
  turn_response_.update(commanded, request.imu->yaw_rate, request.elapsed);
}

// Compares the tire force that the cornering demands with the force that the IMU measures.
// - Demanded: speed times the steered yaw rate, minus the pull of the side slope.
// - A longitudinal shortfall alone is not a slide, because a load or actuator lag can cause it.
// - The wheel-speed sensors and the steering show when the tires are at their grip (see wheels_slipping and
//   understeering).
// - While the tires grip, their slip shows how near the grip the drive is.
// - The drive in the friction circle is the IMU acceleration plus the modeled and learned road load. A torque drive
//   limits it to the commanded drive. A speed drive does not (see MpcConfig::speed_driven).
template<MotionModel Model>
void MpcController<Model>::observe_grip(const VehicleState& measured, const ControlRequest& request)
{
  lateral_gravity_ = request.imu ? request.imu->lateral_gravity : 0.0;
  if (not request.imu or request.elapsed <= 0.0) { return; }
  if (at_rest(measured)) {
    // The ground holds the vehicle. The estimator sees no force and no slide, so its caution rises with time.
    grip_.update({}, request.elapsed);
    return;
  }
  const auto& imu = *request.imu;
  const auto command = clamp_to_limits(request.previous_command);
  const double nominal_rate = model_.derivative(measured, { .acceleration = 0.0, .turn = command.turn })[speed_index];
  const double tire_drive = imu.longitudinal_acceleration - nominal_rate + disturbance_.estimate();
  const double drive = config_.speed_driven
                         ? tire_drive
                         : std::clamp(tire_drive, std::min(0.0, command.acceleration), std::max(0.0, command.acceleration));
  const double steered_yaw_rate = demanded_yaw_rate(measured, request);
  // The drive that the wheel torque applies: measured if a sensor is present, else inferred.
  const auto drive_applied =
    request.drive.value_or(DriveMeasurement{ .value = tire_drive, .tolerance = config_.inferred_drive_tolerance });
  // The tires supply the cornering force minus the force that the side-slope gravity supplies.
  const auto [demanded, delivered] = grip_forces(measured,
    imu,
    request.drive ? request.drive->sides : std::nullopt,
    { .longitudinal = drive, .lateral = measured.speed * steered_yaw_rate - imu.lateral_gravity },
    steered_yaw_rate,
    { .longitudinal = drive, .lateral = imu.lateral_acceleration - imu.lateral_gravity });
  // The noise of the shortfall: across, the IMU acceleration, the speed times the gyro and the yaw rate times the
  // speed; along, the IMU acceleration.
  const auto& noise = imu.deviations;
  const double lateral_noise =
    std::hypot(noise.lateral_acceleration, measured.speed * noise.yaw_rate, steered_yaw_rate * speed_deviation_);
  const double acceleration_noise = std::max(
    { config_.acceleration_tolerance, noise.longitudinal_acceleration, noise.lateral_acceleration });
  // The command limits a torque drive's reading. The IMU shows the drive without that limit.
  std::optional<PlanarAcceleration> delivered_unlimited;
  if (drive != tire_drive) {
    delivered_unlimited = grip_forces(measured,
      imu,
      request.drive ? request.drive->sides : std::nullopt,
      { .longitudinal = tire_drive, .lateral = measured.speed * steered_yaw_rate - imu.lateral_gravity },
      steered_yaw_rate,
      { .longitudinal = tire_drive, .lateral = imu.lateral_acceleration - imu.lateral_gravity })
                            .second;
  }
  grip_.update({ .demanded = demanded,
                 .delivered = delivered,
                 .saturated = wheels_slipping(measured) or understeering(measured, request),
                 .slip = slip_reading(measured, imu, drive_applied.value).transform([&](double wheel_speed) {
                   const double reference_speed = slip_reference_speed(measured.speed, wheel_speed);
                   return TireSlip{ .ratio = (wheel_speed - measured.speed) / reference_speed,
                     .ratio_tolerance =
                       config_.slip_ratio_tolerance + 2.0 * config_.speed_sensing_tolerance / reference_speed,
                     .ratio_deviation = speed_difference_deviation() / reference_speed,
                     .drive = drive_applied.value,
                     .drive_tolerance = drive_applied.tolerance,
                     .normal_gravity = imu.normal_gravity,
                     .repeat = last_slip_valid_at_ and request.estimate.valid_at <= *last_slip_valid_at_ };
                 }),
                 .acceleration_tolerance = std::hypot(acceleration_noise, standard_gravity * config_.grade_tolerance),
                 .shortfall_tolerance = std::max(lateral_noise, noise.longitudinal_acceleration),
                 .delivered_unlimited = delivered_unlimited },
    request.elapsed);
  last_slip_valid_at_ = request.estimate.valid_at;
}

// The demanded and delivered force, as the grip estimator compares them. A vehicle on sides also uses grip for the
// scrub of a turn and for the yaw acceleration of the body, and one side reaches its grip first.
// - With the drive of each side sensed, both forces are as the half of a side patch that works hardest feels them,
//   both on the half and the split of the delivered reading (see hardest_half_forces). The drives and the gyro show the
//   scrub, so the reading assumes no grip.
// - Otherwise both forces are as the side that works hardest feels them (see hardest_side_force), at the grip at
//   which the delivered force puts that side at its grip.
// Both use the measured yaw acceleration: the sides carry it, whatever the command asks.
template<MotionModel Model>
auto MpcController<Model>::grip_forces(const VehicleState& measured,
  const ImuReading& imu,
  const std::optional<SideDrives>& side_drives,
  const PlanarAcceleration& demanded,
  double demanded_yaw_rate,
  const PlanarAcceleration& delivered) const -> std::pair<PlanarAcceleration, PlanarAcceleration>
{
  if (not config_.side_grip) { return { demanded, delivered }; }
  const auto& vehicle = *config_.side_grip;
  if (side_drives) {
    const auto reading = [&](double lateral, double yaw_rate) {
      return SideForceReading{ .drives = *side_drives,
        .longitudinal = imu.longitudinal_acceleration - imu.longitudinal_gravity,
        .lateral = lateral,
        .yaw_rate = yaw_rate,
        .yaw_acceleration = imu.yaw_acceleration,
        .normal_gravity = imu.normal_gravity };
    };
    const auto forces =
      hardest_half_forces(vehicle, reading(demanded.lateral, demanded_yaw_rate), reading(delivered.lateral, imu.yaw_rate));
    const auto planar = [](const Eigen::Vector2d& felt) {
      return PlanarAcceleration{ .longitudinal = felt.x(), .lateral = felt.y() };
    };
    return { planar(forces.demanded), planar(forces.delivered) };
  }
  const auto motion = [&](double yaw_rate) {
    return TurnMotion{ .speed = measured.speed, .yaw_rate = yaw_rate, .yaw_acceleration = imu.yaw_acceleration };
  };
  const auto felt = [&](double grip, const PlanarAcceleration& force, double yaw_rate) {
    const Eigen::Vector2d hardest =
      hardest_side_force(vehicle, grip, { force.longitudinal, force.lateral }, motion(yaw_rate));
    return PlanarAcceleration{ .longitudinal = hardest.x(), .lateral = hardest.y() };
  };
  const double grip = grip_at_side_limit(vehicle, { delivered.longitudinal, delivered.lateral }, motion(imu.yaw_rate));
  return { felt(grip, demanded, demanded_yaw_rate), felt(grip, delivered, imu.yaw_rate) };
}

// True when the ground speed and the wheel or side speed are both below the least speed for a slip reading. Wheels
// that spin or lock under a vehicle at rest move faster than that speed, so they do not count as at rest.
template<MotionModel Model>
auto MpcController<Model>::at_rest(const VehicleState& measured) const -> bool
{
  const double wheel_speed = wheel_speed_ ? wheel_speed_->value : measured.speed;
  return std::max(std::abs(measured.speed), std::abs(wheel_speed)) < config_.slip_min_speed;
}

// The wheel speed for the slip reading. There is none:
// - while the vehicle turns faster than the slip reading allows,
// - below the least speed for a slip reading,
// - while the steered axle, when the wheel speed includes it, corners harder than it drives. A tire that slides sideways
//   does not roll along its heading, so its wheel speed shows a slip that is not there.
template<MotionModel Model>
auto MpcController<Model>::slip_reading(const VehicleState& measured,
  const ImuReading& imu,
  double drive) const -> std::optional<double>
{
  if (std::abs(imu.yaw_rate) > config_.slip_max_yaw_rate or not wheel_speed_) { return std::nullopt; }
  if (std::max(std::abs(measured.speed), std::abs(wheel_speed_->value)) < config_.slip_min_speed) {
    return std::nullopt;
  }
  if (steered_axle_corners_harder(imu, drive)) { return std::nullopt; }
  return wheel_speed_->value;
}

// True when the wheel speed includes the steered (front) axle and that axle passes more force across the body than
// along it: the cornering of the vehicle and the change of its yaw rate against its share of the drive.
template<MotionModel Model>
auto MpcController<Model>::steered_axle_corners_harder(const ImuReading& imu, double drive) const -> bool
{
  if (not config_.axle_grip or config_.axle_grip->drivetrain.driven_axles == DrivenAxles::rear) { return false; }
  const auto front = axle_shares(*config_.axle_grip, drive, grip_.estimate()).front;
  const double across = front.lateral * (imu.lateral_acceleration - imu.lateral_gravity) + front.yaw * imu.yaw_acceleration;
  return std::abs(across) > std::abs(front.longitudinal * drive);
}

// The speed that the slip ratio uses: the faster of the ground speed and the wheel speed, and at least the floor.
template<MotionModel Model>
auto MpcController<Model>::slip_reference_speed(double ground_speed, double wheel_speed) const -> double
{
  return std::max({ std::abs(ground_speed), std::abs(wheel_speed), config_.slip_reference_floor, 1e-9 });
}

// Wheels that spin or lock show that the tires pass all their grip. This overrides the IMU.
template<MotionModel Model>
auto MpcController<Model>::wheels_slipping(const VehicleState& measured) const -> bool
{
  if (not wheel_speed_) { return false; }
  const double slip = std::abs(wheel_speed_->value - measured.speed);
  const double stated_noise = config_.speed_noise_deviations * speed_difference_deviation();
  const double threshold = std::max(config_.wheel_slip_threshold, stated_noise);
  return slip > threshold + config_.wheel_slip_ratio_threshold * std::abs(measured.speed);
}

// [m/s] The standard deviation of the difference of the wheel speed and the ground speed that their readings state.
template<MotionModel Model>
auto MpcController<Model>::speed_difference_deviation() const -> double
{
  const double wheel_deviation = wheel_speed_ ? wheel_speed_->standard_deviation : 0.0;
  return std::hypot(wheel_deviation, speed_deviation_);
}

// The yaw rate that the turn actuator demands. In an understeer slide the gyro shows only the turn that the tires
// carry. Thus the sensed steering counts when it surely demands more (see surely_steered_yaw_rate).
template<MotionModel Model>
auto MpcController<Model>::demanded_yaw_rate(const VehicleState& measured, const ControlRequest& request) const -> double
{
  const double gyro = request.imu->yaw_rate;
  if (not request.measured_turn) { return gyro; }
  const double steered = surely_steered_yaw_rate(measured, request);
  return std::abs(steered) > std::abs(gyro) ? steered : gyro;
}

// The least yaw rate that the measured turn surely commands: the commanded yaw rate, reduced by the error of the
// kinematic model and by noise_deviations standard deviations of the turn reading (through the model) and of the gyro.
template<MotionModel Model>
auto MpcController<Model>::surely_steered_yaw_rate(const VehicleState& measured, const ControlRequest& request) const
  -> double
{
  const auto& turn = *request.measured_turn;
  const auto yaw_rate_for = [&](double value) {
    return model_.derivative(measured, { .acceleration = 0.0, .turn = value })[yaw_index];
  };
  const double steered = yaw_rate_for(turn.value);
  const double deviation = std::hypot(
    std::abs(yaw_rate_for(turn.value + turn.standard_deviation) - steered), request.imu->deviations.yaw_rate);
  const double surely =
    std::max(0.0, (1.0 - config_.steering_model_tolerance) * std::abs(steered) - config_.grip.noise_deviations * deviation);
  return steered < 0.0 ? -surely : surely;
}

// True when the steering surely demands a turn and the vehicle turns much less. Then the tires cannot carry the turn,
// also at low speed where the cornering force is small.
template<MotionModel Model>
auto MpcController<Model>::understeering(const VehicleState& measured, const ControlRequest& request) const -> bool
{
  if (not request.measured_turn or measured.speed < config_.understeer_min_speed) { return false; }
  const double steered =
    model_.derivative(measured, { .acceleration = 0.0, .turn = request.measured_turn->value })[yaw_index];
  if (std::abs(steered) < config_.understeer_min_yaw_rate) { return false; }
  const double turned = request.imu->yaw_rate * (steered > 0.0 ? 1.0 : -1.0);
  const double surely = std::abs(surely_steered_yaw_rate(measured, request));
  return surely > 0.0 and turned < surely;
}

// Distance from the center to the faces of the friction polygon of the QP. The corners of the polygon are on the circle
// of the grip margin times the estimated grip.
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
  const WithTurnResponse turned{ .model = model_, .response = turn_response_.estimate() };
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
  const auto measured = clamp_speed(request.estimate.state, config_.longitudinal);
  observe(measured, request);
  if (request.reference.tracking == TrackingMode::hold) { return hold(measured, request, compute_start_ms); }
  // Plan with the load and the turn response that the controller observed: the dynamics predict them and the
  // references feed them forward.
  const WithTurnResponse turned{ .model = model_, .response = turn_response_.estimate() };
  const WithLongitudinalDisturbance predictor{ .model = turned, .deceleration = disturbance_.estimate() };
  // The turn weights weigh the yaw rate of the body, so they scale with the square of the turn response.
  auto weights = config_.weights;
  const double response_squared = turn_response_.estimate() * turn_response_.estimate();
  weights.turn *= response_squared;
  weights.turn_rate *= response_squared;
  const auto previous_command = clamp_to_limits(request.previous_command);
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
    const FrictionSetting friction{ .limit = friction_limit(),
      .lateral_gravity = lateral_gravity_,
      .previous_command = previous_command,
      .first_dt = first_dt,
      .step_dt = config_.step_dt,
      .axle_grip = config_.axle_grip ? &*config_.axle_grip : nullptr };
    add_friction_limit(constraints, layout, predictor, nominal_states, nominal_inputs, friction, grip_.estimate());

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
    // Fallback: brake gently with the safe turn input of the model. Clear the old warm start. Keep the observed load,
    // because it is still true for the ground.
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

// A hold of the vehicle at rest: the full service brake, and the safe turn input of the model. Brakes hold a vehicle
// at rest in both directions as far as they can. A linear model of the speed cannot show that, so the hold solves no
// QP. The next plan starts cold.
template<MotionModel Model>
auto MpcController<Model>::hold(const VehicleState& measured, const ControlRequest& request, double compute_start_ms)
  -> ControllerOutput
{
  forget_plan();
  const ControlInput brake{ .acceleration = -config_.longitudinal.max_deceleration,
    .turn = model_.fallback_turn(clamp_to_limits(request.previous_command).turn) };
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
