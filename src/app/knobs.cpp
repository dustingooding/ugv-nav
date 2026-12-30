#include "app/knobs.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <type_traits>
#include <utility>

namespace app {

using control::LongitudinalLimits;
using control::track_width;

namespace {
  constexpr double degrees = 180.0 / std::numbers::pi;

  struct KnobSpec
  {
    std::string key;
    std::string group;
    std::string label;
    std::string unit;
    double min;
    double max;
    double display_scale = 1.0;
    bool logarithmic = false;
    bool integer = false;
  };

  namespace group {
    const std::string horizon = "MPC horizon & model";
    const std::string weights = "MPC cost weights";
    const std::string limits = "Actuator limits (plant + MPC)";
    const std::string plant = "True vehicle (plant)";
    const std::string guidance = "Guidance & speed profile";
    const std::string grip = "Grip learning";
    const std::string impasse = "Impasse evidence";
    const std::string estimator = "State estimator";
    const std::string gate = "Command gate (guided)";
    const std::string direct_gate = "Direct gate";
    const std::string solver = "QP solver (OSQP)";
    const std::string simulation = "Simulation";
    const std::string terrain = "Terrain";
    const std::string traversability = "Traversability cost";
  }// namespace group

  // A coordinate of the position of a pose (0 = x, 1 = y, 2 = z), as a reference that a knob can bind to.
  template<typename Pose> auto position_coordinate(Pose& pose, int axis) -> auto& { return pose.matrix()(axis, 3); }

  // Binds a knob to a numeric field. `access` is a generic lambda that works with const and mutable settings.
  template<typename Access> auto bind(KnobSpec spec, Access access) -> Knob
  {
    return Knob{ .key = std::move(spec.key),
      .group = std::move(spec.group),
      .label = std::move(spec.label),
      .unit = std::move(spec.unit),
      .min = spec.min,
      .max = spec.max,
      .display_scale = spec.display_scale,
      .logarithmic = spec.logarithmic,
      .integer = spec.integer,
      .get = [access](const AppSettings& settings) { return static_cast<double>(access(settings)); },
      .set =
        [access](AppSettings& settings, double value) {
          using Field = std::remove_reference_t<decltype(access(settings))>;
          access(settings) = static_cast<Field>(value);
        } };
  }

  // Binds to a field of the active vehicle setup.
  template<typename Field> auto bind_active(KnobSpec spec, Field field) -> Knob
  {
    return bind(std::move(spec), [field](auto& settings) -> auto& { return with_active_setup(settings, field); });
  }

  // Physical limits: the plant applies them and the controller plans within them, so both use the same value.
  template<typename ControllerAccess, typename PlantAccess>
  auto bind_limit(KnobSpec spec, ControllerAccess controller_access, PlantAccess plant_access) -> Knob
  {
    auto knob = bind(std::move(spec), controller_access);
    knob.set = [=](AppSettings& settings, double value) {
      controller_access(settings) = value;
      plant_access(settings) = value;
    };
    return knob;
  }

  auto bind_longitudinal_limit(KnobSpec spec, double LongitudinalLimits::* field) -> Knob
  {
    auto knob = bind_active(std::move(spec), [field](auto& setup) -> auto& { return setup.mpc.longitudinal.*field; });
    knob.set = [field](AppSettings& settings, double value) {
      with_active_setup(settings, [&](auto& setup) {
        setup.mpc.longitudinal.*field = value;
        setup.plant.longitudinal.*field = value;
      });
    };
    return knob;
  }

  // The wheelbase moves the front axle's middle and its wheels together.
  auto bind_wheelbase() -> Knob
  {
    auto knob = bind({ "plant_wheelbase", group::plant, "True wheelbase", "m", 0.2, 5.0 },
      [](auto& s) -> auto& { return position_coordinate(active_ackermann_setup(s).plant.axles.front, 0); });
    knob.set = [](AppSettings& settings, double value) {
      auto& axles = active_ackermann_setup(settings).plant.axles;
      for (auto* pose : { &axles.front, &axles.front_left, &axles.front_right }) { position_coordinate(*pose, 0) = value; }
    };
    return knob;
  }

  auto shared_horizon_knobs() -> std::vector<Knob>
  {
    return {
      bind_active({ "horizon_steps", group::horizon, "Horizon steps N", "", 5, 60, 1, false, true },
        [](auto& setup) -> auto& { return setup.mpc.horizon_steps; }),
      bind_active({ "step_dt", group::horizon, "Prediction step", "s", 0.02, 0.3 },
        [](auto& setup) -> auto& { return setup.mpc.step_dt; }),
      bind({ "control_period", group::horizon, "Control period", "s", 0.001, 0.2 },
        [](auto& settings) -> auto& { return settings.simulation.control_period; }),
      bind_active({ "sqp_iterations", group::horizon, "SQP iterations", "", 1, 5, 1, false, true },
        [](auto& setup) -> auto& { return setup.mpc.sqp_iterations; }),
      bind(
        { "terrain_aware_prediction", group::horizon, "Terrain-aware prediction (0 = flat)", "", 0, 1, 1, false, true },
        [](auto& settings) -> auto& { return settings.terrain_aware_prediction; }),
    };
  }

  auto shared_weight_knobs(const std::string& turn_name) -> std::vector<Knob>
  {
    const auto weight = [](std::string key, std::string label, auto field) {
      return bind_active({ std::move(key), group::weights, std::move(label), "", 0.01, 100, 1, true }, field);
    };
    return {
      weight("w_lateral", "Lateral error", [](auto& s) -> auto& { return s.mpc.weights.lateral; }),
      weight("w_longitudinal", "Longitudinal error", [](auto& s) -> auto& { return s.mpc.weights.longitudinal; }),
      weight("w_heading", "Heading error", [](auto& s) -> auto& { return s.mpc.weights.heading; }),
      weight("w_speed", "Speed error", [](auto& s) -> auto& { return s.mpc.weights.speed; }),
      weight("w_acceleration", "Acceleration effort", [](auto& s) -> auto& { return s.mpc.weights.acceleration; }),
      weight("w_turn", turn_name + " effort (vs feedforward)", [](auto& s) -> auto& { return s.mpc.weights.turn; }),
      weight("w_acceleration_rate", "Jerk", [](auto& s) -> auto& { return s.mpc.weights.acceleration_rate; }),
      weight("w_turn_rate", turn_name + " rate", [](auto& s) -> auto& { return s.mpc.weights.turn_rate; }),
      bind_active({ "w_terminal", group::weights, "Terminal factor", "x", 1, 50, 1, true },
        [](auto& s) -> auto& { return s.mpc.weights.terminal_factor; }),
      bind_active({ "w_soft_limits", group::weights, "Soft-limit violation", "", 1, 1e5, 1, true },
        [](auto& s) -> auto& { return s.mpc.weights.constraint_violation; }),
    };
  }

  auto shared_longitudinal_knobs() -> std::vector<Knob>
  {
    return {
      bind_longitudinal_limit({ "max_acceleration", group::limits, "Max acceleration", "m/s²", 0.2, 12.0 },
        &LongitudinalLimits::max_acceleration),
      bind_longitudinal_limit({ "max_deceleration", group::limits, "Max deceleration", "m/s²", 0.2, 10.0 },
        &LongitudinalLimits::max_deceleration),
      bind_longitudinal_limit(
        { "max_speed", group::limits, "Top speed", "m/s", 0.5, 40.0 }, &LongitudinalLimits::max_speed),
    };
  }

  auto shared_noise_knobs() -> std::vector<Knob>
  {
    return {
      bind({ "noise_position", group::plant, "Position noise σ", "m", 0.0, 1.0 },
        [](auto& s) -> auto& { return s.simulation.noise.position; }),
      bind({ "noise_yaw", group::plant, "Heading noise σ", "deg", 0.0, 0.1, degrees },
        [](auto& s) -> auto& { return s.simulation.noise.yaw; }),
      bind({ "noise_speed", group::plant, "Speed noise σ", "m/s", 0.0, 1.0 },
        [](auto& s) -> auto& { return s.simulation.noise.speed; }),
      bind({ "noise_acceleration", group::plant, "IMU acceleration noise σ", "m/s²", 0.0, 1.0 },
        [](auto& s) -> auto& { return s.simulation.noise.acceleration; }),
      bind({ "noise_yaw_rate", group::plant, "Gyro noise σ", "deg/s", 0.0, 0.1, degrees },
        [](auto& s) -> auto& { return s.simulation.noise.yaw_rate; }),
      bind({ "noise_wheel_speed", group::plant, "Wheel-speed noise σ", "m/s", 0.0, 1.0 },
        [](auto& s) -> auto& { return s.simulation.noise.wheel_speed; }),
    };
  }

  // True body properties. The prediction model of the controller uses the same values.
  auto shared_body_knobs() -> std::vector<Knob>
  {
    return {
      bind_active(
        { "mass", group::plant, "Mass", "kg", 1, 5000, 1, true }, [](auto& s) -> auto& { return s.plant.body.mass; }),
      bind_active({ "rolling_resistance", group::plant, "Rolling resistance C_rr", "", 0.0, 0.2 },
        [](auto& s) -> auto& { return s.plant.body.rolling_resistance; }),
      bind_active({ "drag_area", group::plant, "Drag area C_d·A", "m²", 0.0, 3.0 },
        [](auto& s) -> auto& { return s.plant.body.drag_area; }),
      bind_active({ "traction", group::plant, "Traction μ", "", 0.1, 1.2 },
        [](auto& s) -> auto& { return s.plant.body.traction_coefficient; }),
      bind_active({ "max_drive_power", group::plant, "Max drive power", "kW", 1'000, 400'000, 0.001, true },
        [](auto& s) -> auto& { return s.plant.body.max_drive_power; }),
    };
  }

  auto terrain_knobs() -> std::vector<Knob>
  {
    return {
      bind({ "terrain_scale", group::terrain, "Terrain height scale", "x", 0.0, 3.0 },
        [](auto& s) -> auto& { return s.terrain_scale; }),
      bind({ "surface_grip_scale", group::terrain, "Surface grip scale", "x", 0.1, 1.5 },
        [](auto& s) -> auto& { return s.surface_grip_scale; }),
    };
  }

  auto traversability_knobs() -> std::vector<Knob>
  {
    return {
      bind({ "cost_risk", group::traversability, "Risk on uncertain ground", "σ", 0.0, 3.0 },
        [](auto& s) -> auto& { return s.costmap.planner.ground.risk; }),
      bind({ "unknown_ground_grip", group::traversability, "Grip of unknown ground", "x", 0.05, 1.0 },
        [](auto& s) -> auto& { return s.costmap.planner.ground.unknown.grip; }),
      bind({ "unknown_ground_drag", group::traversability, "Drag of unknown ground", "x", 0.3, 10.0 },
        [](auto& s) -> auto& { return s.costmap.planner.ground.unknown.drag; }),
    };
  }

  auto shared_guidance_knobs() -> std::vector<Knob>
  {
    return {
      bind_active({ "cruise_speed", group::guidance, "Cruise speed", "m/s", 0.5, 30.0 },
        [](auto& s) -> auto& { return s.speed_profile.cruise_speed; }),
      bind_active({ "max_lateral_acceleration", group::guidance, "Max lateral accel", "m/s²", 0.3, 8.0 },
        [](auto& s) -> auto& { return s.speed_profile.max_lateral_acceleration; }),
      bind_active({ "profile_acceleration", group::guidance, "Profile acceleration", "m/s²", 0.2, 5.0 },
        [](auto& s) -> auto& { return s.speed_profile.max_acceleration; }),
      bind_active({ "profile_deceleration", group::guidance, "Profile deceleration", "m/s²", 0.2, 8.0 },
        [](auto& s) -> auto& { return s.speed_profile.max_deceleration; }),
      bind_active({ "waypoint_tolerance", group::guidance, "Waypoint tolerance", "m", 0.1, 5.0 },
        [](auto& s) -> auto& { return s.guidance.waypoint_tolerance; }),
      bind_active({ "cross_track_deadband", group::guidance, "Cross-track deadband", "m", 0.05, 3.0 },
        [](auto& s) -> auto& { return s.guidance.cross_track_deadband; }),
      bind_active({ "recovery_distance", group::guidance, "Recovery distance", "m", 0.2, 15.0 },
        [](auto& s) -> auto& { return s.guidance.recovery_distance; }),
      bind_active({ "recovery_speed_floor", group::guidance, "Recovery speed floor", "", 0.05, 1.0 },
        [](auto& s) -> auto& { return s.guidance.recovery_speed_floor; }),
      bind_active({ "lethal_margin", group::guidance, "Margin to lethal ground and zones", "m", 0.2, 5.0 },
        [](auto& s) -> auto& { return s.guidance.lethal_margin; }),
      bind_active({ "brake_reaction_time", group::guidance, "Brake reaction time", "s", 0.0, 2.0 },
        [](auto& s) -> auto& { return s.guidance.brake_reaction_time; }),
      bind_active({ "better_ground_share", group::guidance, "Better ground sensed: share for the speed", "", 0.0, 1.0 },
        [](auto& s) -> auto& { return s.guidance.better_ground_share; }),
      bind_active({ "better_learned_share", group::guidance, "Better ground learned: share for the speed", "", 0.0, 1.0 },
        [](auto& s) -> auto& { return s.guidance.better_learned_share; }),
      bind_active({ "worse_ground_share", group::guidance, "Worse ground found: share for the speed", "", 0.0, 1.0 },
        [](auto& s) -> auto& { return s.guidance.worse_ground_share; }),
      bind_active(
        { "shift_enabled", group::guidance, "Shift: cheaper ground beside the path (1 = on)", "", 0, 1, 1, false, true },
        [](auto& s) -> auto& { return s.guidance.shift.enabled; }),
      bind_active({ "shift_most_offset", group::guidance, "Shift: most beside the path", "m", 0.0, 10.0 },
        [](auto& s) -> auto& { return s.guidance.shift.most_offset; }),
      bind_active({ "shift_worse_than_planned", group::guidance, "Shift: how much worse the path must be", "", 0.0, 1.0 },
        [](auto& s) -> auto& { return s.guidance.shift.worse_than_planned; }),
      bind_active({ "shift_least_confidence", group::guidance, "Shift: least confidence of the ground", "", 0.1, 1.0 },
        [](auto& s) -> auto& { return s.guidance.shift.least_confidence; }),
      bind_active({ "shift_least_gain", group::guidance, "Shift: least gain", "cost·m", 0.0, 2000.0 },
        [](auto& s) -> auto& { return s.guidance.shift.least_gain; }),
      bind_active({ "shift_offset_price", group::guidance, "Shift: price of 1 m beside the path", "cost/m", 0.0, 20.0 },
        [](auto& s) -> auto& { return s.guidance.shift.offset_price; }),
      bind_active({ "shift_look_beyond", group::guidance, "Shift: ground assumed past the local map", "m", 0.0, 30.0 },
        [](auto& s) -> auto& { return s.guidance.shift.look_beyond; }),
      bind_active({ "shift_bend_share", group::guidance, "Shift: share of the lateral limit", "", 0.1, 1.0 },
        [](auto& s) -> auto& { return s.guidance.shift.bend_share; }),
      bind_active({ "shift_waypoint_share", group::guidance, "Shift: share of the waypoint tolerance", "", 0.0, 1.0 },
        [](auto& s) -> auto& { return s.guidance.shift.waypoint_share; }),
      bind_active({ "slowing_position_deviation", group::guidance, "Position σ that slows (dead reckoning)", "m", 0.2, 10.0 },
        [](auto& s) -> auto& { return s.guidance.slowing_position_deviation; }),
      bind_active({ "most_position_deviation", group::guidance, "Position σ that stops (dead reckoning)", "m", 0.5, 20.0 },
        [](auto& s) -> auto& { return s.guidance.most_position_deviation; }),
    };
  }

  auto shared_estimator_knobs() -> std::vector<Knob>
  {
    return {
      bind_active({ "filter_position_gate", group::estimator, "Position gate (GNSS)", "σ", 2.0, 15.0 },
        [](auto& s) -> auto& { return s.state_estimator.filter.position_gate.most_deviations; }),
      bind_active({ "filter_wheel_gate", group::estimator, "Wheel-speed gate", "σ", 1.5, 10.0 },
        [](auto& s) -> auto& { return s.state_estimator.filter.wheel_gate_deviations; }),
    };
  }

  auto shared_grip_knobs() -> std::vector<Knob>
  {
    return {
      bind_active({ "grip_margin", group::grip, "Grip margin (share of learned grip)", "", 0.5, 1.0 },
        [](auto& s) -> auto& { return s.mpc.grip_margin; }),
      bind_active({ "grip_drop_time_constant", group::grip, "Shortfall time constant τ", "s", 0.02, 2.0, 1, true },
        [](auto& s) -> auto& { return s.ground_estimator.grip.drop_time_constant; }),
      bind_active({ "grip_recovery_rate", group::grip, "Recovery rate after a slide", "m/s³", 0.005, 1.0, 1, true },
        [](auto& s) -> auto& { return s.ground_estimator.grip.recovery_rate; }),
      bind_active({ "grip_caution_rate", group::grip, "Caution rate (light drive)", "m/s³", 0.0, 3.0 },
        [](auto& s) -> auto& { return s.ground_estimator.grip.caution_rate; }),
      bind_active({ "grip_probe_rate", group::grip, "Probe rate (hard drive)", "m/s³", 0.0, 5.0 },
        [](auto& s) -> auto& { return s.ground_estimator.grip.probe_rate; }),
      bind_active({ "grip_probe_fraction", group::grip, "Probe fraction", "", 0.3, 1.0 },
        [](auto& s) -> auto& { return s.ground_estimator.grip.probe_fraction; }),
    };
  }

  auto shared_impasse_knobs() -> std::vector<Knob>
  {
    return {
      bind_active({ "impasse_stall_time", group::impasse, "Stall time", "s", 1.0, 30.0 },
        [](auto& s) -> auto& { return s.guidance.impasse.stall_time; }),
      bind_active({ "impasse_stall_distance", group::impasse, "Stall distance", "m", 0.05, 3.0 },
        [](auto& s) -> auto& { return s.guidance.impasse.stall_distance; }),
      bind_active({ "impasse_slide_growth", group::impasse, "Slide growth", "m", 0.05, 3.0 },
        [](auto& s) -> auto& { return s.guidance.impasse.slide_growth; }),
    };
  }

  auto shared_solver_and_simulation_knobs() -> std::vector<Knob>
  {
    auto tolerance = bind_active({ "solver_tolerance", group::solver, "Abs/rel tolerance", "", 1e-6, 1e-1, 1, true },
      [](auto& s) -> auto& { return s.mpc.solver.absolute_tolerance; });
    tolerance.set = [](AppSettings& settings, double value) {
      with_active_setup(settings, [&](auto& setup) {
        setup.mpc.solver.absolute_tolerance = value;
        setup.mpc.solver.relative_tolerance = value;
      });
    };
    return {
      bind_active({ "solver_max_iterations", group::solver, "Max ADMM iterations", "", 10, 10000, 1, true, true },
        [](auto& s) -> auto& { return s.mpc.solver.max_iterations; }),
      std::move(tolerance),
      bind({ "time_scale", group::simulation, "Time scale", "x", 0.1, 5.0, 1, true },
        [](auto& s) -> auto& { return s.time_scale; }),
    };
  }

  auto ackermann_specific_knobs() -> std::vector<Knob>
  {
    return {
      bind({ "model_wheelbase", group::horizon, "Model wheelbase", "m", 0.2, 5.0 },
        [](auto& s) -> auto& { return active_ackermann_setup(s).controller_model.wheelbase; }),
      bind_limit(
        { "max_steering_angle", group::limits, "Max steering angle", "deg", 0.1, 0.8, degrees },
        [](auto& s) -> auto& { return active_ackermann_setup(s).controller_model.max_steering_angle; },
        [](auto& s) -> auto& { return active_ackermann_setup(s).plant.steering.max_steering_angle; }),
      bind_limit(
        { "max_steering_rate", group::limits, "Max steering rate", "deg/s", 0.1, 8.0, degrees },
        [](auto& s) -> auto& { return active_ackermann_setup(s).controller_model.max_steering_rate; },
        [](auto& s) -> auto& { return active_ackermann_setup(s).plant.steering.max_steering_rate; }),
      bind_wheelbase(),
      bind({ "center_of_mass_x", group::plant, "Center of mass ahead of rear axle", "m", 0.0, 5.0 },
        [](auto& s) -> auto& {
          return position_coordinate(active_ackermann_setup(s).plant.chassis.center_of_mass, 0);
        }),
      bind({ "center_of_mass_height", group::plant, "Center of mass height", "m", 0.05, 2.0 },
        [](auto& s) -> auto& {
          return position_coordinate(active_ackermann_setup(s).plant.chassis.center_of_mass, 2);
        }),
      bind({ "front_brake_share", group::plant, "Front brake share", "", 0.0, 1.0 },
        [](auto& s) -> auto& { return active_ackermann_setup(s).plant.front_brake_share; }),
      bind({ "steering_lag", group::plant, "Steering lag τ", "s", 0.0, 1.0 },
        [](auto& s) -> auto& { return active_ackermann_setup(s).plant.steering_time_constant; }),
      bind({ "acceleration_lag", group::plant, "Drive/brake lag τ", "s", 0.0, 1.0 },
        [](auto& s) -> auto& { return active_ackermann_setup(s).plant.acceleration_time_constant; }),
      bind({ "gate_most_yaw_acceleration", group::gate, "Most yaw accel of a command", "deg/s²", 2.0, 60.0, degrees },
        [](auto& s) -> auto& { return active_ackermann_setup(s).drive.command_gate.most_yaw_acceleration; }),
      bind({ "gate_command_timeout", group::gate, "Command timeout", "s", 0.1, 1.0 },
        [](auto& s) -> auto& { return active_ackermann_setup(s).drive.command_gate.command_timeout; }),
      bind({ "direct_gate_turn_rate_margin", group::direct_gate, "Turn rate margin of a command", "×", 1.0, 5.0 },
        [](auto& s) -> auto& { return active_ackermann_setup(s).drive.direct_gate.turn_rate_margin; }),
      bind({ "direct_gate_speed_allowance", group::direct_gate, "Speed allowance of the stop", "m/s", 0.0, 2.0 },
        [](auto& s) -> auto& { return active_ackermann_setup(s).drive.direct_gate.speed_allowance; }),
      bind({ "direct_gate_speed_gain", group::direct_gate, "Speed gain of the stop", "1/s", 0.0, 10.0 },
        [](auto& s) -> auto& { return active_ackermann_setup(s).drive.direct_gate.speed_gain; }),
      bind({ "direct_gate_timeout", group::direct_gate, "Command and speed timeout", "s", 0.1, 1.0 },
        [](auto& s) -> auto& { return active_ackermann_setup(s).drive.direct_gate.timeout; }),
    };
  }

  // The distance between the sides. The sides stay on either side of base_link, the same distance from it.
  auto plant_track_width_knob() -> Knob
  {
    auto knob = bind({ "plant_track_width", group::plant, "True track width", "m", 0.4, 3.0 },
      [](auto& s) -> auto& { return position_coordinate(active_skid_steer_setup(s).plant.sides.left, 1); });
    knob.get = [](const AppSettings& settings) { return track_width(active_skid_steer_setup(settings).plant.sides); };
    knob.set = [](AppSettings& settings, double value) {
      auto& sides = active_skid_steer_setup(settings).plant.sides;
      position_coordinate(sides.left, 1) = 0.5 * value;
      position_coordinate(sides.right, 1) = -0.5 * value;
    };
    return knob;
  }

  auto skid_steer_specific_knobs() -> std::vector<Knob>
  {
    return {
      bind({ "model_track_width", group::horizon, "Model track width", "m", 0.4, 3.0 },
        [](auto& s) -> auto& { return active_skid_steer_setup(s).controller_model.track_width; }),
      bind_limit(
        { "max_side_speed", group::limits, "Max side speed", "m/s", 0.5, 20.0 },
        [](auto& s) -> auto& { return active_skid_steer_setup(s).controller_model.max_side_speed; },
        [](auto& s) -> auto& { return active_skid_steer_setup(s).plant.limits.max_side_speed; }),
      bind_limit(
        { "max_yaw_rate", group::limits, "Max yaw rate", "deg/s", 0.1, 4.0, degrees },
        [](auto& s) -> auto& { return active_skid_steer_setup(s).controller_model.max_yaw_rate; },
        [](auto& s) -> auto& { return active_skid_steer_setup(s).plant.limits.max_yaw_rate; }),
      bind({ "slip_lead", group::horizon, "Side slip lead (speed drive)", "m/s", 0.1, 3.0 },
        [](auto& s) -> auto& { return active_skid_steer_setup(s).drive.slip_lead; }),
      bind({ "max_yaw_acceleration", group::limits, "Max yaw accel (MPC)", "deg/s²", 0.2, 10.0, degrees },
        [](auto& s) -> auto& { return active_skid_steer_setup(s).controller_model.max_yaw_acceleration; }),
      plant_track_width_knob(),
      bind({ "side_contact_length", group::plant, "Side patch length", "m", 0.3, 3.0 },
        [](auto& s) -> auto& { return active_skid_steer_setup(s).plant.sides.contact_length; }),
      bind({ "skid_steer_center_of_mass_height", group::plant, "Center of mass height", "m", 0.1, 2.0 },
        [](auto& s) -> auto& { return position_coordinate(active_skid_steer_setup(s).plant.chassis.center_of_mass, 2); }),
      bind({ "side_lag", group::plant, "Side drive lag τ", "s", 0.0, 1.0 },
        [](auto& s) -> auto& { return active_skid_steer_setup(s).plant.side_time_constant; }),
      bind({ "max_side_acceleration", group::plant, "Side acceleration limit", "m/s²", 0.2, 20.0 },
        [](auto& s) -> auto& { return active_skid_steer_setup(s).plant.max_side_acceleration; }),
    };
  }

  auto assemble(std::vector<std::vector<Knob>> parts) -> std::vector<Knob>
  {
    std::vector<Knob> knobs;
    for (auto& part : parts) { std::ranges::move(part, std::back_inserter(knobs)); }
    // Keep each group together for display, with the order in each group unchanged.
    const std::vector<std::string> order{ group::horizon,
      group::weights,
      group::limits,
      group::plant,
      group::terrain,
      group::guidance,
      group::grip,
      group::impasse,
      group::estimator,
      group::solver,
      group::simulation };
    std::ranges::stable_sort(
      knobs, {}, [&](const Knob& knob) { return std::ranges::find(order, knob.group) - order.begin(); });
    return knobs;
  }
}// namespace

KnobRegistry::KnobRegistry()
  : ackermann_knobs_{ assemble({ shared_horizon_knobs(),
      ackermann_specific_knobs(),
      shared_weight_knobs("Steering"),
      shared_longitudinal_knobs(),
      shared_noise_knobs(),
      shared_body_knobs(),
      terrain_knobs(),
      traversability_knobs(),
      shared_guidance_knobs(),
      shared_grip_knobs(),
      shared_impasse_knobs(),
      shared_estimator_knobs(),
      shared_solver_and_simulation_knobs() }) },
    skid_steer_knobs_{ assemble({ shared_horizon_knobs(),
      skid_steer_specific_knobs(),
      shared_weight_knobs("Yaw-rate"),
      shared_longitudinal_knobs(),
      shared_noise_knobs(),
      shared_body_knobs(),
      terrain_knobs(),
      traversability_knobs(),
      shared_guidance_knobs(),
      shared_grip_knobs(),
      shared_impasse_knobs(),
      shared_estimator_knobs(),
      shared_solver_and_simulation_knobs() }) }
{}

auto KnobRegistry::knobs(VehicleKind vehicle) const -> const std::vector<Knob>&
{
  return is_ackermann(vehicle) ? ackermann_knobs_ : skid_steer_knobs_;
}

auto KnobRegistry::find(VehicleKind vehicle, std::string_view key) const -> const Knob*
{
  const auto& list = knobs(vehicle);
  const auto found = std::ranges::find(list, key, &Knob::key);
  return found == list.end() ? nullptr : &*found;
}

auto KnobRegistry::apply(AppSettings& settings, std::string_view key, double value) const -> bool
{
  const auto* knob = find(active_kind(settings), key);
  if (knob == nullptr or not std::isfinite(value)) { return false; }
  double clamped = std::clamp(value, knob->min, knob->max);
  if (knob->integer) { clamped = std::round(clamped); }
  knob->set(settings, clamped);
  return true;
}

}// namespace app
