#pragma once

#include "control/axle_grip.hpp"
#include "control/control_cycle_input.hpp"
#include "control/drive_command.hpp"
#include "control/guided_drive.hpp"
#include "control/reference.hpp"
#include "control/side_drive_command.hpp"
#include "control/side_grip.hpp"
#include "control/speed_profile.hpp"
#include "control/tipping.hpp"
#include "control/tracking_controller.hpp"
#include "control/vehicle_state.hpp"
#include "costmap/footprint.hpp"

namespace control {

// The travel frame of a vehicle that backs up: base_link, turned by 180° about its z axis. Its x axis points along the
// travel, toward the tail. In it, the vehicle drives forward: its speed is positive, and the heading is the direction of
// travel. ControlRuntime gives this view to the guidance, the ground estimator, the controller and the drive, so they
// have no case for reverse.
// - A position in `map` stays the same. So do the slope of the ground, the covariance of the pose, the yaw rate and all
//   that the vehicle learned of the ground.
// - A speed, a force or an acceleration along the body or across it changes its sign.
// - A steering angle changes its sign, and a turn that is a yaw rate does not (see TurnInput).
// - The left side of the vehicle is on the right of the travel.
// A vehicle that drives forward has base_link as its travel frame, and needs none of these functions.

// What the body measures, in the travel frame.
[[nodiscard]] auto in_travel_frame(VehicleState state) -> VehicleState;
[[nodiscard]] auto in_travel_frame(ControlCycleInput input, TurnInput turn_input) -> ControlCycleInput;

// What the control side plans in the travel frame, on the body.
[[nodiscard]] auto in_body_frame(VehicleState state) -> VehicleState;
// The acceleration is along the heading of the frame, thus it changes its sign.
[[nodiscard]] auto in_body_frame(const ControlInput& input, TurnInput turn_input) -> ControlInput;
[[nodiscard]] auto in_body_frame(ReferenceTrajectory reference) -> ReferenceTrajectory;
[[nodiscard]] auto in_body_frame(ControllerOutput output, TurnInput turn_input) -> ControllerOutput;

// The commands of the drives. That of a direct drive has its acceleration along the travel and the reverse gear. A drive
// that holds a speed gets a speed below zero.
[[nodiscard]] auto in_body_frame(const DriveCommand& command) -> DriveCommand;
[[nodiscard]] auto in_body_frame(const SideDriveCommand& command) -> SideDriveCommand;
[[nodiscard]] auto in_body_frame(const GuidedCommand& command) -> GuidedCommand;

// The vehicle, as its travel frame has it. Each part keeps its name: the front axle is the one at the nose, which is
// behind the other one in the travel. Only the sides change places, because their names give the sign of a turn.
// A part that is mirrored twice is the same part.
[[nodiscard]] auto mirrored(Chassis chassis) -> Chassis;
[[nodiscard]] auto mirrored(const Axles& axles) -> Axles;
[[nodiscard]] auto mirrored(const Sides& sides) -> Sides;
[[nodiscard]] auto mirrored(AxleGripLayout vehicle) -> AxleGripLayout;
[[nodiscard]] auto mirrored(SideGripLayout vehicle) -> SideGripLayout;
[[nodiscard]] auto mirrored(const TippingGeometry& geometry) -> TippingGeometry;
[[nodiscard]] auto mirrored(const costmap::Footprint& footprint) -> costmap::Footprint;
// The highest speed is the one of the travel.
[[nodiscard]] auto mirrored(LongitudinalLimits limits) -> LongitudinalLimits;
[[nodiscard]] auto mirrored(GroundCapability ground) -> GroundCapability;

// The speed profile of a vehicle that backs up: its cruise speed is at most SpeedProfileParams::max_reverse_speed. The
// way back to the profile of the nose is not possible, because the cruise speed can be lower.
[[nodiscard]] auto mirrored(SpeedProfileParams profile) -> SpeedProfileParams;

}// namespace control
