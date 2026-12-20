#pragma once

#include <array>
#include <utility>

#include "control/chassis.hpp"
#include "control/imu_mount.hpp"
#include "control/surface.hpp"
#include "control/terrain.hpp"
#include "control/track_drive_command.hpp"
#include "control/vehicle_body.hpp"
#include "sim/vehicle_plant.hpp"
#include "sim/wheeled_body.hpp"

namespace sim {

using control::Chassis;
using control::ControlInput;
using control::ImuReading;
using control::LongitudinalLimits;
using control::MountedImuReading;
using control::pose_at;
using control::SurfaceField;
using control::Terrain;
using control::TrackDriveCommand;
using control::TrackDrives;
using control::TrackLoads;
using control::Tracks;
using control::VehicleBody;
using control::VehicleState;

// The limits of the track drive.
struct TrackDriveLimits
{
  double max_track_speed{ 5.0 };// [m/s]
  double max_yaw_rate{ 1.5 };// [rad/s] of the track speed difference
};

struct SkidSteerPlantParams
{
  TrackDriveLimits limits{};
  // The drive mixes the yaw rate command into track speeds with the track width times this factor (as the wheel
  // separation multiplier of a ROS diff_drive_controller). It calibrates the drive for the scrub of the track patches,
  // so that the body yaws at about the commanded rate on firm ground. Without it the body yaws at about
  // 1 / (1 + (k_across / k_along) · (L / 2w)²) of the rate, with k the stiffnesses of the track and L / w the patch
  // length over the track width: 3/4 for the default tracks.
  double track_width_multiplier{ 1.35 };
  double track_time_constant{ 0.15 };
  double max_track_acceleration{ 4.0 };
  // [m/s²] The most force of the motor of each track, per unit mass of the vehicle, to drive or to brake. The motors
  // share `body.max_drive_power`: a motor drives with at least half of it, and with the power that the other motor
  // does not use. A motor that brakes its track gives its power to the other motor.
  double max_track_force{ 5.0 };
  LongitudinalLimits longitudinal{ .max_acceleration = 5.0, .max_deceleration = 3.0, .max_speed = 4.0 };
  // Tracked vehicles: high rolling resistance, low top speed, modest power. Tracks grip loose ground well, so the drive
  // can climb on mud, where rolling resistance takes most of the traction.
  VehicleBody body{ .mass = 600.0,
    .rolling_resistance = 0.06,
    .drag_area = 0.8,
    .traction_coefficient = 0.9,
    .max_drive_power = 8'000.0 };
  // Tracks grip over a long patch. They keep their grip to a higher slip and lose little of it when they slide.
  TractionCurve traction{ .longitudinal_stiffness = 13.5, .cornering_stiffness = 18.0, .sliding_fraction = 0.9 };
  // base_link lies on the ground at the middle of the two track patches. A box of 1.6 m by 1.2 m by 0.6 m.
  Chassis chassis{ .center_of_mass = pose_at(0.0, 0.0, 0.45),
    .inertia = Eigen::Vector3d{ 90.0, 146.0, 200.0 }.asDiagonal(),
    .imu = pose_at(0.3, 0.0, 0.7),
    .outline = { { -0.8, -0.6 }, { 0.8, -0.6 }, { 0.8, 0.6 }, { -0.8, 0.6 } } };
  Tracks tracks{};
};

// The fraction of its grip that each track uses: the larger of the fractions of the front and rear halves of its
// patch. A half that slides, spins or locks uses all of its grip.
struct TrackGripUse
{
  double left{};
  double right{};
};

// Skid-steer drive on two tracks:
// - The speed setpoint of the drive moves to the commanded speed at the commanded rate (see TrackDriveCommand).
// - The setpoint and the yaw rate command mix into left and right track speed targets, with the calibrated track
//   width. Lagged, acceleration-limited and saturated track drives follow the targets.
// - Each track motor holds its track speed while its force and its power allow. Past them, it applies its limit and
//   the track runs at the slip of that force. The drive has no limit on the slip: a track spins as fast as its speed
//   target on ground that cannot take its force.
// - Each track meets the ground at the front half and the rear half of its patch (see step_wheeled_body). Each half
//   has the load that the load transfer gives it, and the grip of the ground under it.
// - A turn needs the patch ends to slide sideways (scrub). Thus the body yaws slower than the track speeds ask.
// - The vehicle slides laterally when a side slope is more than the friction of the tracks.
// - The tracks hold the vehicle on a grade that they can grip.
class SkidSteerPlant
{
public:
  SkidSteerPlant(SkidSteerPlantParams params,
    VehicleState initial_state,
    Terrain terrain = {},
    SurfaceField surface = {});

  void step(const TrackDriveCommand& command, double dt);
  void reset(const VehicleState& state);
  void set_params(const SkidSteerPlantParams& params) { params_ = params; }
  void set_terrain(Terrain terrain);
  void set_surface(SurfaceField surface) { surface_ = std::move(surface); }
  void displace(double lateral_offset, double yaw_offset);

  [[nodiscard]] auto state() const -> const VehicleState& { return state_; }
  [[nodiscard]] auto actuators() const -> const ControlInput& { return actuators_; }
  [[nodiscard]] auto params() const -> const SkidSteerPlantParams& { return params_; }
  [[nodiscard]] auto terrain() const -> const Terrain& { return terrain_; }
  [[nodiscard]] auto surface() const -> const SurfaceField& { return surface_; }
  [[nodiscard]] auto net_acceleration() const -> double { return net_acceleration_; }
  [[nodiscard]] auto lateral_slip() const -> double { return sim::lateral_slip(body_, terrain_); }
  // What the IMU at `chassis.imu` reads.
  [[nodiscard]] auto imu() const -> MountedImuReading { return at_mount(imu_, params_.chassis.imu); }
  [[nodiscard]] auto track_loads() const -> const TrackLoads& { return track_loads_; }
  [[nodiscard]] auto track_grip_used() const -> const TrackGripUse& { return track_grip_used_; }
  [[nodiscard]] auto left_track_speed() const -> double { return left_track_speed_; }
  [[nodiscard]] auto right_track_speed() const -> double { return right_track_speed_; }
  // [m/s] Mean track speed, as the track encoders read it. It is more than the ground speed while the tracks spin.
  [[nodiscard]] auto wheel_speed() const -> double { return 0.5 * (left_track_speed_ + right_track_speed_); }
  // [m/s²] Drive that the track motors apply, per unit mass, as their torque sensors read it. The tracks run at the
  // commanded speed, so the motors apply the force that the tracks pass to the ground.
  [[nodiscard]] auto applied_drive() const -> double { return applied_drive_; }
  // [m/s²] The drive of each track, as the torque sensor of its motor reads it. The two add up to applied_drive().
  [[nodiscard]] auto applied_track_drives() const -> const TrackDrives& { return applied_track_drives_; }

private:
  void update_speed_setpoint(const TrackDriveCommand& command, double dt);
  [[nodiscard]] auto motor_limits(double track_speed, double load_share, double other_power) const -> MotorLimits;
  [[nodiscard]] auto track_toward(double current, double target, double dt) const -> double;
  // The ground under a point of the vehicle at `offset` in base_link.
  [[nodiscard]] auto ground_under(const Eigen::Vector2d& offset) const -> VehicleBody;
  [[nodiscard]] auto contacts(const TrackLoads& loads) const -> std::array<WheelInput, 4>;
  [[nodiscard]] auto body_geometry() const -> BodyGeometry;

  SkidSteerPlantParams params_;
  VehicleState state_;
  Terrain terrain_;
  SurfaceField surface_;
  WheeledBodyState body_;
  ControlInput actuators_{};// the drive that the tracks pass and the yaw rate that the track speeds ask for
  double net_acceleration_{};
  double speed_setpoint_{};
  double left_track_speed_{};
  double right_track_speed_{};
  double applied_drive_{};
  double left_track_power_{};// [W/kg] the power of the left motor in the last step, negative while it brakes
  double right_track_power_{};
  TrackGripUse track_grip_used_{};
  TrackDrives applied_track_drives_{};
  Eigen::Vector2d ground_force_{ Eigen::Vector2d::Zero() };// the sum of the ground forces in base_link
  TrackLoads track_loads_{};
  ImuReading imu_{};// at the mount point, in the axes of base_link
};

static_assert(VehiclePlant<SkidSteerPlant, TrackDriveCommand>);

}// namespace sim
