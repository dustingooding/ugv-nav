#pragma once

#include <array>
#include <string_view>
#include <utility>

#include "config/fields.hpp"
#include "control/ackermann_model.hpp"
#include "control/axle_grip.hpp"
#include "control/chassis.hpp"
#include "control/drivetrain.hpp"
#include "control/ground_costmap.hpp"
#include "control/guidance_runner.hpp"
#include "control/ground_estimator.hpp"
#include "control/mpc_controller.hpp"
#include "control/path.hpp"
#include "control/skid_steer_model.hpp"
#include "control/speed_profile.hpp"
#include "control/surface.hpp"
#include "control/terrain.hpp"
#include "control/side_grip.hpp"
#include "control/side_speed_drive.hpp"
#include "control/vehicle_body.hpp"

// The fields of the control-side parameter structures, in SI units.
namespace config {

template<> struct EnumNames<control::DrivenAxles>
{
  static constexpr std::array names{ std::pair{ control::DrivenAxles::front, std::string_view{ "front" } },
    std::pair{ control::DrivenAxles::rear, std::string_view{ "rear" } },
    std::pair{ control::DrivenAxles::all, std::string_view{ "all" } } };
};

template<> struct EnumNames<control::Differential>
{
  static constexpr std::array names{ std::pair{ control::Differential::open, std::string_view{ "open" } },
    std::pair{ control::Differential::limited_slip, std::string_view{ "limited_slip" } },
    std::pair{ control::Differential::locked, std::string_view{ "locked" } } };
};

template<> struct EnumNames<control::PathClosure>
{
  static constexpr std::array names{ std::pair{ control::PathClosure::open, std::string_view{ "open" } },
    std::pair{ control::PathClosure::closed, std::string_view{ "closed" } } };
};

template<typename Visitor> void describe(Visitor& visitor, control::LongitudinalLimits& limits)
{
  visitor.field("max_acceleration", limits.max_acceleration);
  visitor.field("max_deceleration", limits.max_deceleration);
  visitor.field("max_speed", limits.max_speed);
  visitor.field("max_reverse_speed", limits.max_reverse_speed);
}

template<typename Visitor> void describe(Visitor& visitor, control::VehicleBody& body)
{
  visitor.field("mass", body.mass);
  visitor.field("rolling_resistance", body.rolling_resistance);
  visitor.field("drag_area", body.drag_area);
  visitor.field("traction_coefficient", body.traction_coefficient);
  visitor.field("max_drive_power", body.max_drive_power);
}

template<typename Visitor> void describe(Visitor& visitor, control::SuspensionResponse& suspension)
{
  visitor.field("pitch_gradient", suspension.pitch_gradient);
  visitor.field("roll_gradient", suspension.roll_gradient);
  visitor.field("frequency", suspension.frequency);
  visitor.field("damping", suspension.damping);
}

template<typename Visitor> void describe(Visitor& visitor, control::Chassis& chassis)
{
  visitor.field("center_of_mass", chassis.center_of_mass);
  visitor.field("inertia", chassis.inertia);
  visitor.field("imu", chassis.imu);
  visitor.field("gnss_antenna", chassis.gnss_antenna);
  visitor.field("outline", chassis.outline);
  visitor.field("suspension", chassis.suspension);
  visitor.field("side_slip", chassis.slip.side);
  visitor.field("wheel_slip", chassis.slip.wheel);
}

template<typename Visitor> void describe(Visitor& visitor, control::Axles& axles)
{
  visitor.field("front", axles.front);
  visitor.field("rear", axles.rear);
  visitor.field("front_left", axles.front_left);
  visitor.field("front_right", axles.front_right);
  visitor.field("rear_left", axles.rear_left);
  visitor.field("rear_right", axles.rear_right);
}

template<typename Visitor> void describe(Visitor& visitor, control::Sides& sides)
{
  visitor.field("left", sides.left);
  visitor.field("right", sides.right);
  visitor.field("contact_length", sides.contact_length);
}

template<typename Visitor> void describe(Visitor& visitor, control::Drivetrain& drivetrain)
{
  visitor.field("driven_axles", drivetrain.driven_axles);
  visitor.field("center_differential", drivetrain.center_differential);
  visitor.field("torque_bias_ratio", drivetrain.torque_bias_ratio);
}

template<typename Visitor> void describe(Visitor& visitor, control::AxleGripLayout& layout)
{
  visitor.field("chassis", layout.chassis);
  visitor.field("axles", layout.axles);
  visitor.field("mass", layout.mass);
  visitor.field("drivetrain", layout.drivetrain);
  visitor.field("front_brake_share", layout.front_brake_share);
}

template<typename Visitor> void describe(Visitor& visitor, control::SideGripLayout& layout)
{
  visitor.field("chassis", layout.chassis);
  visitor.field("sides", layout.sides);
  visitor.field("mass", layout.mass);
  visitor.field("cornering_stiffness", layout.cornering_stiffness);
}

template<typename Visitor> void describe(Visitor& visitor, control::AckermannModel& model)
{
  visitor.field("wheelbase", model.wheelbase);
  visitor.field("max_steering_angle", model.max_steering_angle);
  visitor.field("max_steering_rate", model.max_steering_rate);
}

template<typename Visitor> void describe(Visitor& visitor, control::SkidSteerModel& model)
{
  visitor.field("track_width", model.track_width);
  visitor.field("max_side_speed", model.max_side_speed);
  visitor.field("max_yaw_rate", model.max_yaw_rate);
  visitor.field("max_yaw_acceleration", model.max_yaw_acceleration);
}

template<typename Visitor> void describe(Visitor& visitor, control::MpcWeights& weights)
{
  visitor.field("lateral", weights.lateral);
  visitor.field("longitudinal", weights.longitudinal);
  visitor.field("heading", weights.heading);
  visitor.field("speed", weights.speed);
  visitor.field("acceleration", weights.acceleration);
  visitor.field("turn", weights.turn);
  visitor.field("acceleration_rate", weights.acceleration_rate);
  visitor.field("turn_rate", weights.turn_rate);
  visitor.field("terminal_factor", weights.terminal_factor);
  visitor.field("constraint_violation", weights.constraint_violation);
}

template<typename Visitor> void describe(Visitor& visitor, control::QpSettings& solver)
{
  visitor.field("max_iterations", solver.max_iterations);
}

template<typename Visitor> void describe(Visitor& visitor, control::QpCheckSettings& check)
{
  visitor.field("enabled", check.enabled);
  visitor.field("move", check.move);
  visitor.field("distance", check.distance);
}

template<typename Visitor> void describe(Visitor& visitor, control::GripEstimatorParams& grip)
{
  visitor.field("nominal", grip.nominal);
  visitor.field("drop_time_constant", grip.drop_time_constant);
  visitor.field("recovery_rate", grip.recovery_rate);
  visitor.field("shortfall_threshold", grip.shortfall_threshold);
  visitor.field("noise_deviations", grip.noise_deviations);
  visitor.field("initial", grip.initial);
  visitor.field("probe_rate", grip.probe_rate);
  visitor.field("probe_fraction", grip.probe_fraction);
  visitor.field("caution_rate", grip.caution_rate);
  visitor.field("tire_stiffness", grip.tire_stiffness);
  visitor.field("slip_change_deviation", grip.slip_change_deviation);
  visitor.field("slip_min_drive", grip.slip_min_drive);
  visitor.field("sliding_tolerance", grip.sliding_tolerance);
  visitor.field("headroom", grip.headroom);
  visitor.field("ceiling_before_slide", grip.ceiling_before_slide);
  visitor.field("longest_rest", grip.longest_rest);
  visitor.field("urgent_headroom", grip.urgent_headroom);
  visitor.field("regain_rate", grip.regain_rate);
  visitor.field("slide_fraction", grip.slide_fraction);
  visitor.field("least_grip", grip.least_grip);
}

template<typename Visitor> void describe(Visitor& visitor, control::TurnResponseParams& response)
{
  visitor.field("time_constant", response.time_constant);
  visitor.field("min_yaw_rate", response.min_yaw_rate);
  visitor.field("least_response", response.least_response);
}

template<typename Visitor> void describe(Visitor& visitor, control::MpcConfig& mpc)
{
  visitor.field("horizon_steps", mpc.horizon_steps);
  visitor.field("step_dt", mpc.step_dt);
  visitor.field("sqp_iterations", mpc.sqp_iterations);
  visitor.field("weights", mpc.weights);
  visitor.field("longitudinal", mpc.longitudinal);
  visitor.field("solver", mpc.solver);
  visitor.field("qp_check", mpc.qp_check);
  visitor.field("real_time_budget_ms", mpc.real_time_budget_ms);
  visitor.field("grip_margin", mpc.grip_margin);
  visitor.field("axle_grip", mpc.axle_grip);
}

template<typename Visitor> void describe(Visitor& visitor, control::SlipAngleParams& slip_angle)
{
  visitor.field("cornering_stiffness", slip_angle.cornering_stiffness);
  visitor.field("cornering_stiffness_tolerance", slip_angle.cornering_stiffness_tolerance);
  visitor.field("margin", slip_angle.margin);
  visitor.field("axle_mismatch", slip_angle.axle_mismatch);
  visitor.field("change_time_constant", slip_angle.change_time_constant);
}

// The limits and the axle layout are not configuration here: they are those of the MPC. Whether the vehicle is
// speed-driven follows from its drive.
template<typename Visitor> void describe(Visitor& visitor, control::GroundEstimatorConfig& estimator)
{
  visitor.field("disturbance_time_constant", estimator.disturbance_time_constant);
  visitor.field("grip", estimator.grip);
  visitor.field("side_grip", estimator.side_grip);
  visitor.field("turn_response", estimator.turn_response);
  visitor.field("inferred_drive_tolerance", estimator.inferred_drive_tolerance);
  visitor.field("wheel_inertia_ratio", estimator.wheel_inertia_ratio);
  visitor.field("rolling_resistance_in_wheels", estimator.rolling_resistance_in_wheels);
  visitor.field("air_drag", estimator.air_drag);
  visitor.field("slip_ratio_tolerance", estimator.slip_ratio_tolerance);
  visitor.field("speed_sensing_tolerance", estimator.speed_sensing_tolerance);
  visitor.field("speed_noise_deviations", estimator.speed_noise_deviations);
  visitor.field("acceleration_tolerance", estimator.acceleration_tolerance);
  visitor.field("grade_tolerance", estimator.grade_tolerance);
  visitor.field("resistance_model_tolerance", estimator.resistance_model_tolerance);
  visitor.field("slip_reference_floor", estimator.slip_reference_floor);
  visitor.field("peak_slip_margin", estimator.peak_slip_margin);
  visitor.field("peak_slip_least_margin", estimator.peak_slip_least_margin);
  visitor.field("peak_slip_min_speed", estimator.peak_slip_min_speed);
  visitor.field("slip_min_speed", estimator.slip_min_speed);
  visitor.field("slip_max_yaw_rate", estimator.slip_max_yaw_rate);
  visitor.field("steering_model_tolerance", estimator.steering_model_tolerance);
  visitor.field("wheel_slip_threshold", estimator.wheel_slip_threshold);
  visitor.field("wheel_slip_ratio_threshold", estimator.wheel_slip_ratio_threshold);
  visitor.field("understeer_min_speed", estimator.understeer_min_speed);
  visitor.field("understeer_min_yaw_rate", estimator.understeer_min_yaw_rate);
  visitor.field("slip_angle", estimator.slip_angle);
}

// The ground capability is not configuration: the planner builds it from the map and the vehicle.
template<typename Visitor> void describe(Visitor& visitor, control::SpeedProfileParams& profile)
{
  visitor.field("cruise_speed", profile.cruise_speed);
  visitor.field("max_lateral_acceleration", profile.max_lateral_acceleration);
  visitor.field("max_acceleration", profile.max_acceleration);
  visitor.field("max_deceleration", profile.max_deceleration);
  visitor.field("drive_swing_rate", profile.drive_swing_rate);
  visitor.field("turning_radius", profile.turning_radius);
  visitor.field("min_turning_radius", profile.min_turning_radius);
  visitor.field("turn_tolerance", profile.turn_tolerance);
}

template<typename Visitor> void describe(Visitor& visitor, control::ImpasseMonitorParams& impasse)
{
  visitor.field("stall_time", impasse.stall_time);
  visitor.field("stall_distance", impasse.stall_distance);
  visitor.field("least_asked_speed", impasse.least_asked_speed);
  visitor.field("slide_growth", impasse.slide_growth);
}

// The largest offset is not configuration: it is the recovery distance of the guidance.
template<typename Visitor> void describe(Visitor& visitor, control::PoseSmootherParams& smoothing)
{
  visitor.field("acceleration", smoothing.acceleration);
  visitor.field("turn_acceleration", smoothing.turn_acceleration);
  visitor.field("largest_turn", smoothing.largest_turn);
}

template<typename Visitor> void describe(Visitor& visitor, control::ShiftParams& shift)
{
  visitor.field("enabled", shift.enabled);
  visitor.field("most_offset", shift.most_offset);
  visitor.field("waypoint_share", shift.waypoint_share);
  visitor.field("worse_than_planned", shift.worse_than_planned);
  visitor.field("least_confidence", shift.least_confidence);
  visitor.field("least_gain", shift.least_gain);
  visitor.field("offset_price", shift.offset_price);
  visitor.field("look_beyond", shift.look_beyond);
  visitor.field("bend_share", shift.bend_share);
  visitor.field("steepest", shift.steepest);
  visitor.field("interval", shift.interval);
}

template<typename Visitor> void describe(Visitor& visitor, control::GuidanceParams& guidance)
{
  visitor.field("waypoint_tolerance", guidance.waypoint_tolerance);
  visitor.field("cross_track_deadband", guidance.cross_track_deadband);
  visitor.field("projection_window", guidance.projection_window);
  visitor.field("recovery_distance", guidance.recovery_distance);
  visitor.field("recovery_speed_floor", guidance.recovery_speed_floor);
  visitor.field("stopped_speed", guidance.stopped_speed);
  visitor.field("arrival_dwell", guidance.arrival_dwell);
  visitor.field("pass_margin", guidance.pass_margin);
  visitor.field("impasse", guidance.impasse);
  visitor.field("solver_failure_time", guidance.solver_failure_time);
  visitor.field("lethal_margin", guidance.lethal_margin);
  visitor.field("nudge_speed", guidance.nudge_speed);
  visitor.field("slowing_position_deviation", guidance.slowing_position_deviation);
  visitor.field("most_position_deviation", guidance.most_position_deviation);
  visitor.field("backup_speed_share", guidance.backup_speed_share);
  visitor.field("brake_reaction_time", guidance.brake_reaction_time);
  visitor.field("crawl_speed", guidance.crawl_speed);
  visitor.field("better_ground_share", guidance.better_ground_share);
  visitor.field("better_learned_share", guidance.better_learned_share);
  visitor.field("worse_ground_share", guidance.worse_ground_share);
  visitor.field("least_look_ahead", guidance.least_look_ahead);
  visitor.field("look_ahead_braking", guidance.look_ahead_braking);
  visitor.field("shift", guidance.shift);
  visitor.field("smoothing", guidance.smoothing);
}

template<typename Visitor> void describe(Visitor& visitor, control::SideSpeedDriveParams& drive)
{
  visitor.field("slip_lead", drive.slip_lead);
}

// The cost of unknown ground does not come from configuration (see control::unknown_ground_cost).
template<typename Visitor> void describe(Visitor& visitor, costmap::CostmapParams& params)
{
  visitor.field("inflation_margin", params.inflation_margin);
  visitor.field("cost_scaling_factor", params.cost_scaling_factor);
  visitor.field("lethal_confidence", params.lethal_confidence);
}

template<typename Visitor> void describe(Visitor& visitor, control::GroundCostWeights& weights)
{
  visitor.field("slope", weights.slope);
  visitor.field("capability", weights.capability);
  visitor.field("grip", weights.grip);
  visitor.field("resistance", weights.resistance);
}

template<typename Visitor> void describe(Visitor& visitor, control::UnknownGround& ground)
{
  visitor.field("grip", ground.grip);
  visitor.field("drag", ground.drag);
  visitor.field("confidence", ground.confidence);
}

template<typename Visitor> void describe(Visitor& visitor, control::GroundCostParams& params)
{
  visitor.field("weights", params.weights);
  visitor.field("headings", params.headings);
  visitor.field("crawl_speed", params.crawl_speed);
  visitor.field("very_steep_angle", params.very_steep_angle);
  visitor.field("unknown", params.unknown);
  visitor.field("risk", params.risk);
  visitor.field("grade_spread", params.grade_spread);
}

template<typename Visitor> void describe(Visitor& visitor, control::Hill& hill)
{
  visitor.field("x", hill.x);
  visitor.field("y", hill.y);
  visitor.field("height", hill.height);
  visitor.field("radius", hill.radius);
}

template<typename Visitor> void describe(Visitor& visitor, control::Escarpment& escarpment)
{
  visitor.field("from_x", escarpment.from_x);
  visitor.field("from_y", escarpment.from_y);
  visitor.field("to_x", escarpment.to_x);
  visitor.field("to_y", escarpment.to_y);
  visitor.field("height", escarpment.height);
  visitor.field("wall", escarpment.wall);
  visitor.field("ramp", escarpment.ramp);
}

// Sampled elevation (a DEM) comes from its own input, not from configuration.
template<typename Visitor> void describe(Visitor& visitor, control::Terrain& terrain)
{
  visitor.field("grade_east", terrain.grade_east);
  visitor.field("grade_north", terrain.grade_north);
  visitor.field("hills", terrain.hills);
  visitor.field("escarpments", terrain.escarpments);
}

template<typename Visitor> void describe(Visitor& visitor, control::SurfacePatch& patch)
{
  visitor.field("x", patch.x);
  visitor.field("y", patch.y);
  visitor.field("radius", patch.radius);
  visitor.field("grip", patch.grip);
  visitor.field("drag", patch.drag);
}

template<typename Visitor> void describe(Visitor& visitor, control::SurfaceStrip& strip)
{
  visitor.field("points", strip.points);
  visitor.field("width", strip.width);
  visitor.field("edge", strip.edge);
  visitor.field("grip", strip.grip);
  visitor.field("drag", strip.drag);
}

template<typename Visitor> void describe(Visitor& visitor, control::SurfaceField& surface)
{
  visitor.field("grip", surface.grip);
  visitor.field("drag", surface.drag);
  visitor.field("patches", surface.patches);
  visitor.field("strips", surface.strips);
}

// A waypoint in the map frame, as in the waypoint files: [x_east, y_north] [m].
template<> struct Codec<control::Waypoint>
{
  static void read(const Json& document, control::Waypoint& value, const std::string& path)
  {
    if (not document.is_array() or document.size() != 2) {
      throw ConfigError(display_path(path) + ": expected [x, y], found " + document.dump());
    }
    Codec<double>::read(document[0], value.x, element_path(path, 0));
    Codec<double>::read(document[1], value.y, element_path(path, 1));
  }
  static auto write(const control::Waypoint& value) -> Json { return Json::array({ value.x, value.y }); }
};

}// namespace config
