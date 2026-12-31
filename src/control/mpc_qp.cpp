#include "control/mpc_qp.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace control {

namespace {
  constexpr int acceleration_index = 0;
  constexpr int turn_index = 1;
  constexpr int speed_index = 3;

  constexpr auto acceleration_of(int step) -> int { return input_size * step + acceleration_index; }
  constexpr auto turn_of(int step) -> int { return input_size * step + turn_index; }

  constexpr auto form_count(const MpcQpInput& input) -> int
  {
    const int steps = static_cast<int>(input.steps.size());
    return steps + 1 + steps * (input.axle_grip != nullptr ? 2 : 1);
  }

  constexpr auto slack_count(const MpcQpInput& input) -> int
  {
    return static_cast<int>(input.steps.size()) * (input.coupled_limits.empty() ? 2 : 3);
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
}// namespace

// A tire force within a bound, for one axle or for the whole vehicle at one step:
// - along the body: longitudinal · a_k, with a_k the acceleration input,
// - across the body: the form `lateral` + lateral_constant,
// - the bound: bound + bound_transfer · a_k.
struct MpcQp::FrictionPolygon
{
  int acceleration{};// the index of a_k among the expressions of the QP
  int lateral{};
  int slack{};
  double longitudinal{};
  double lateral_constant{};
  double bound{};
  double bound_transfer{};
};

void MpcQp::resize(const MpcQpInput& input)
{
  const int steps = static_cast<int>(input.steps.size());
  const int inputs = input_size * steps;
  if (horizon_.steps() != steps) {
    horizon_.resize(steps);
    qp_.hessian.setZero(inputs, inputs);
    qp_.gradient.setZero(inputs);
    qp_.input_lower.setZero(inputs);
    qp_.input_upper.setZero(inputs);
    for (auto* form : { &speed_, &lateral_force_, &yaw_rate_, &previous_yaw_rate_, &axle_force_ }) {
      form->gradient.setZero(inputs);
    }
  }
  if (qp_.forms.rows() != inputs or qp_.forms.cols() != form_count(input)) {
    qp_.forms.setZero(inputs, form_count(input));
  }
  qp_.slack_count = slack_count(input);
}

auto MpcQp::assemble(const MpcQpInput& input) -> const CondensedQp&
{
  resize(input);
  qp_.hessian.setZero();
  qp_.gradient.setZero();
  qp_.rows.clear();
  qp_.slack_weight = input.weights.constraint_violation;
  // The input weights are on the diagonal of the Hessian, and no other cost has a negative curvature. So its smallest
  // eigenvalue is at least the smaller one of them. The check of a solution needs a number that is clearly below it.
  qp_.least_curvature = 0.5 * std::min(input.weights.acceleration, input.weights.turn);

  predict(input);
  add_input_cost(input);
  add_rate_cost(input);
  add_input_bounds(input);
  add_turn_rate_limits(input);
  add_speed_range(input);
  add_coupled_limits(input);
  add_friction_limits(input);
  return qp_;
}

// The states of the horizon, their cost, and the speeds as forms.
void MpcQp::predict(const MpcQpInput& input)
{
  const int steps = horizon_.steps();
  const auto dynamics = [&](int k) -> const LinearizedDynamics& { return input.steps[static_cast<std::size_t>(k)].dynamics; };
  horizon_.start(to_vector(input.measured));
  for (int k = 0; k < steps; ++k) { horizon_.append(k, dynamics(k)); }

  const auto target = [&](int k) -> const StateVector& { return input.reference.states[static_cast<std::size_t>(k)]; };
  const auto weight = [&](int k) -> StateMatrix {
    const double factor = k == steps ? input.weights.terminal_factor : 1.0;
    return factor * state_weight(input.weights, target(k)[2], input.reference.tracking);
  };
  horizon_.add_state_cost(weight, target, dynamics, qp_.hessian, qp_.gradient);

  const StepForm speed{ .state = StateVector::Unit(speed_index) };
  speed_constants_.clear();
  for (int k = 0; k <= steps; ++k) {
    horizon_.express(k, speed, speed_);
    qp_.forms.col(k) = speed_.gradient;
    speed_constants_.push_back(speed_.constant);
  }
}

void MpcQp::add_input_cost(const MpcQpInput& input)
{
  const InputVector weight{ input.weights.acceleration, input.weights.turn };
  for (int k = 0; k < horizon_.steps(); ++k) {
    const int first = input_size * k;
    qp_.hessian.diagonal().segment<input_size>(first) += weight;
    qp_.gradient.segment<input_size>(first) -= weight.cwiseProduct(input.reference.inputs[static_cast<std::size_t>(k)]);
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
void MpcQp::add_rate_cost(const MpcQpInput& input)
{
  const InputVector rate_weights{ input.weights.acceleration_rate, input.weights.turn_rate };
  const InputVector first_weight = rate_weights / (input.first_dt * input.step_dt);
  const InputVector weight = rate_weights / (input.step_dt * input.step_dt);
  const auto& feedforward = input.reference.imposed_inputs;
  const auto planned_change = [&](int k) -> InputVector {
    return feedforward[static_cast<std::size_t>(k)] - feedforward[static_cast<std::size_t>(k - 1)];
  };

  // The first interval has no feedforward before it. Extrapolate the planned rate over it.
  const InputVector first_change = horizon_.steps() > 1 ? InputVector{ planned_change(1) * (input.first_dt / input.step_dt) }
                                                        : InputVector{ InputVector::Zero() };
  auto diagonal = qp_.hessian.diagonal();
  auto gradient = [&](int k) { return qp_.gradient.segment<input_size>(input_size * k); };
  diagonal.head<input_size>() += first_weight;
  gradient(0) -= first_weight.cwiseProduct(to_vector(input.previous_command) + first_change);

  for (int k = 1; k < horizon_.steps(); ++k) {
    const int current = input_size * k;
    const int previous = current - input_size;
    diagonal.segment<input_size>(current) += weight;
    diagonal.segment<input_size>(previous) += weight;
    qp_.hessian.block<input_size, input_size>(current, previous).diagonal() -= weight;
    const InputVector weighted_change = weight.cwiseProduct(planned_change(k));
    gradient(k) -= weighted_change;
    gradient(k - 1) += weighted_change;
  }
}

// The limits of the inputs, and the first turn within the turn rate of the previous command.
void MpcQp::add_input_bounds(const MpcQpInput& input)
{
  for (int k = 0; k < horizon_.steps(); ++k) {
    qp_.input_lower.segment<input_size>(input_size * k) << -input.longitudinal.max_deceleration, -input.turn.max_turn;
    qp_.input_upper.segment<input_size>(input_size * k) << input.longitudinal.max_acceleration, input.turn.max_turn;
  }
  const double first_change = input.turn.max_turn_rate * input.first_dt;
  double& lower = qp_.input_lower[turn_of(0)];
  double& upper = qp_.input_upper[turn_of(0)];
  lower = std::max(lower, input.previous_command.turn - first_change);
  upper = std::min(upper, input.previous_command.turn + first_change);
}

void MpcQp::add_turn_rate_limits(const MpcQpInput& input)
{
  const double change = input.turn.max_turn_rate * input.step_dt;
  for (int k = 1; k < horizon_.steps(); ++k) {
    qp_.rows.push_back({ .first = turn_of(k),
      .first_coefficient = 1.0,
      .second = turn_of(k - 1),
      .second_coefficient = -1.0,
      .lower = -change,
      .upper = change });
  }
}

// Forward driving only, within the top speed: 0 <= v_k <= v_max, with a slack.
// - Zero acceleration is always allowed, so the bounds are feasible from any clamped initial speed. The cost
//   penalizes jerk. No hard constraint limits it.
// - On a slope that is too steep for the drive or the brakes, the prediction leaves this range. The real vehicle
//   then stays on its brakes. The slack keeps the QP feasible.
void MpcQp::add_speed_range(const MpcQpInput& input)
{
  for (int k = 1; k <= horizon_.steps(); ++k) {
    const double constant = speed_constants_[static_cast<std::size_t>(k)];
    const QpRow speed{ .first = qp_.input_count() + k, .first_coefficient = 1.0, .slack = k - 1 };
    QpRow lower = speed;
    lower.slack_coefficient = 1.0;
    lower.lower = -constant;
    qp_.rows.push_back(lower);
    QpRow upper = speed;
    upper.slack_coefficient = -1.0;
    upper.upper = input.longitudinal.max_speed - constant;
    qp_.rows.push_back(upper);
  }
}

// lower − s_k <= a v_k + b turn_k <= upper + s_k, with one s_k >= 0 for all coupled limits at step k.
void MpcQp::add_coupled_limits(const MpcQpInput& input)
{
  const int steps = horizon_.steps();
  for (int k = 0; k < steps; ++k) {
    for (const auto& limit : input.coupled_limits) {
      const double constant = limit.speed_coefficient * speed_constants_[static_cast<std::size_t>(k)];
      const QpRow sum{ .first = qp_.input_count() + k,
        .first_coefficient = limit.speed_coefficient,
        .second = turn_of(k),
        .second_coefficient = limit.turn_coefficient,
        .slack = 2 * steps + k };
      QpRow upper = sum;
      upper.slack_coefficient = -1.0;
      upper.upper = limit.upper - constant;
      qp_.rows.push_back(upper);
      QpRow lower = sum;
      lower.slack_coefficient = 1.0;
      lower.lower = limit.lower - constant;
      qp_.rows.push_back(lower);
    }
  }
}

// Keeps the tire forces within the grip at each step of the horizon: one polygon for the whole vehicle, or one for each
// axle of a vehicle with an axle layout (see axle_shares). One slack s_k >= 0 softens all rows of step k.
void MpcQp::add_friction_limits(const MpcQpInput& input)
{
  const int steps = horizon_.steps();
  int form = steps + 1;// after the speeds
  const auto add_form = [&](const HorizonForm& force) {
    qp_.forms.col(form) = force.gradient;
    return qp_.input_count() + form++;
  };
  previous_yaw_rate_.gradient.setZero();
  previous_yaw_rate_.constant = input.previous_yaw_rate;

  for (int k = 0; k < steps; ++k) {
    const auto& step = input.steps[static_cast<std::size_t>(k)];
    horizon_.express(k, step.lateral_force, lateral_force_);
    if (input.axle_grip == nullptr) {
      add_friction_polygon({ .acceleration = acceleration_of(k),
        .lateral = add_form(lateral_force_),
        .slack = steps + k,
        .longitudinal = 1.0,
        .lateral_constant = lateral_force_.constant,
        .bound = input.friction_limit });
      continue;
    }

    horizon_.express(k, step.yaw_rate, yaw_rate_);
    const double dt = k == 0 ? input.first_dt : input.step_dt;
    for (const auto& axle : axle_shares(*input.axle_grip, step.nominal_acceleration, input.grip).both()) {
      // Across the body: lateral × a_y + yaw × ṙ, with ṙ the change of the yaw rate since the step before.
      const double yaw = axle.yaw / dt;
      axle_force_.gradient =
        axle.lateral * lateral_force_.gradient + yaw * (yaw_rate_.gradient - previous_yaw_rate_.gradient);
      axle_force_.constant =
        axle.lateral * lateral_force_.constant + yaw * (yaw_rate_.constant - previous_yaw_rate_.constant);
      add_friction_polygon({ .acceleration = acceleration_of(k),
        .lateral = add_form(axle_force_),
        .slack = steps + k,
        .longitudinal = axle.longitudinal,
        .lateral_constant = axle_force_.constant,
        .bound = input.friction_limit * axle.load,
        .bound_transfer = input.friction_limit * axle.load_transfer });
    }
    std::swap(previous_yaw_rate_, yaw_rate_);
  }
}

// A 16-sided polygon: each face is at the bound from the center, |longitudinal cos θ + lateral sin θ| <= bound,
// θ = 11.25° + k·22.5°. The slack softens all rows. An infinite bound gives the same rows with no limit, so the sizes of
// the QP stay the same.
// Faces at 11.25° + k·22.5° from straight ahead put the corners on the circle straight ahead, behind and at the two
// sides. Thus pure drive, pure braking and pure cornering can use the full circle. Combinations lose at most 2%.
void MpcQp::add_friction_polygon(const FrictionPolygon& polygon)
{
  const bool bounded = std::isfinite(polygon.bound);
  const double transfer = bounded ? polygon.bound_transfer : 0.0;
  constexpr int face_pairs = 8;
  for (int face = 0; face < face_pairs; ++face) {
    const double normal = (std::numbers::pi / face_pairs) * (face + 0.5);
    const double along = std::cos(normal) * polygon.longitudinal;
    const double across = std::sin(normal);
    const double constant = across * polygon.lateral_constant;
    const auto row = [&](double acceleration_coefficient, double slack_coefficient) -> QpRow {
      return { .first = polygon.acceleration,
        .first_coefficient = acceleration_coefficient,
        .second = polygon.lateral,
        .second_coefficient = across,
        .slack = polygon.slack,
        .slack_coefficient = slack_coefficient };
    };
    // projection − bound − s <= 0 and projection + bound + s >= 0
    QpRow below = row(along - transfer, -1.0);
    QpRow above = row(along + transfer, 1.0);
    if (bounded) {
      below.upper = polygon.bound - constant;
      above.lower = -polygon.bound - constant;
    }
    qp_.rows.push_back(below);
    qp_.rows.push_back(above);
  }
}

}// namespace control
