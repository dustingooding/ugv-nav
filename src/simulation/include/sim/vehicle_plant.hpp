#pragma once

#include <cmath>
#include <concepts>

#include "control/drive_command.hpp"
#include "control/imu_mount.hpp"
#include "control/side_drive_command.hpp"
#include "control/terrain.hpp"
#include "control/vehicle_state.hpp"
#include "sim/body_motion.hpp"

namespace sim {

using control::ControlInput;
using control::VehicleState;

// The simulated "real" vehicle: it receives commands of its drive and integrates its own dynamics, which differ from
// the model.
template<typename Plant, typename Command = control::DriveCommand>
concept VehiclePlant =
  requires(Plant plant, const Plant& const_plant, const Command& command, const VehicleState& state, double value) {
    plant.step(command, value);
    plant.reset(state);
    plant.displace(value, value);
    { const_plant.state() } -> std::convertible_to<VehicleState>;
    // The acceleration and turn (steering angle or yaw rate) that the actuators give, in the input units of the model.
    { const_plant.actuators() } -> std::convertible_to<ControlInput>;
  };

// What a plant can have beyond that. The simulation reads each of these only from a plant that has it. A method with
// another name or type is a missing capability with no compile error, so each plant asserts what it has.

// An IMU at its mount, which reads in its own axes.
template<typename Plant>
concept HasMountedImu = requires(const Plant& plant) {
  { plant.imu() } -> std::same_as<control::MountedImuReading>;
};

// A drive that also moves the vehicle backward.
template<typename Plant>
concept HasTravelDirection = requires(const Plant& plant) {
  { plant.travel_direction() } -> std::same_as<control::TravelDirection>;
};

// The mean speed of the driven wheels or sides [m/s].
template<typename Plant>
concept HasWheelSpeed = requires(const Plant& plant) {
  { plant.wheel_speed() } -> std::same_as<double>;
};

// The speed of base_link to the left [m/s].
template<typename Plant>
concept HasLateralSlip = requires(const Plant& plant) {
  { plant.lateral_slip() } -> std::same_as<double>;
};

// The drive that the motors pass to the ground [m/s²].
template<typename Plant>
concept HasAppliedDrive = requires(const Plant& plant) {
  { plant.applied_drive() } -> std::same_as<double>;
};

// A motor for each side, whose drives add up to the applied drive.
template<typename Plant>
concept HasSideDrives = HasAppliedDrive<Plant> and requires(const Plant& plant) {
  { plant.applied_side_drives() } -> std::convertible_to<control::SideDrives>;
};

template<typename Plant>
concept HasTerrain = requires(const Plant& plant) {
  { plant.terrain() } -> std::convertible_to<const control::Terrain&>;
};

// The true motion of the body in space. For a plant without it, the simulation makes the motion from the pose on the
// ground and the tilt on the suspension (see BodyMotionTracker).
template<typename Plant>
concept HasBodyMotion = requires(const Plant& plant) {
  { plant.body_motion() } -> std::same_as<BodyMotion>;
};

// A body that can tip over and stay down.
template<typename Plant>
concept CanRollOver = requires(const Plant& plant) {
  { plant.rolled_over() } -> std::same_as<bool>;
};

// An autopilot that drives the vehicle inside the plant, with its outputs from −1 to 1. It learns when a command
// arrives.
template<typename Plant>
concept HasAutopilot = requires(Plant plant, const Plant& const_plant) {
  plant.command_arrived();
  plant.vehicle();
  { const_plant.steering() } -> std::same_as<double>;
  { const_plant.throttle() } -> std::same_as<double>;
};

// How each axle meets the ground (see AxleContactModes).
template<typename Plant>
concept HasAxleContacts = requires(const Plant& plant) {
  plant.axle_contact_modes().front;
  plant.axle_contact_modes().rear;
};

// The capabilities that each vehicle of this library has.
template<typename Plant>
concept HasVehicleSensors = HasMountedImu<Plant> and HasWheelSpeed<Plant> and HasLateralSlip<Plant>
                            and HasAppliedDrive<Plant> and HasTerrain<Plant>;

}// namespace sim

namespace sim {

// Moves a pose sideways (positive = left) and rotates it. Tests use it to inject disturbances.
inline auto displaced(VehicleState state, double lateral_offset, double yaw_offset) -> VehicleState
{
  state.x -= lateral_offset * std::sin(state.yaw);
  state.y += lateral_offset * std::cos(state.yaw);
  state.yaw += yaw_offset;
  return state;
}

}// namespace sim
