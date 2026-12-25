#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include <Eigen/Geometry>
#include <ardupilotmega/mavlink.h>

#include "control/guided_drive.hpp"
#include "control/imu_mount.hpp"

// The MAVLink boundary between the companion computer and an ArduRover autopilot. Messages are MAVLink v2 frames. The
// conversions take the map frame (east, north, up; yaw counterclockwise from east) and the FLU axes of the vehicle to
// the NED frame (north, east, down; yaw clockwise from north) and the FRD axes of MAVLink, and back.
namespace mavlink_link {

using Bytes = std::vector<std::uint8_t>;

// The system and the component that send or receive a message.
struct Endpoint
{
  std::uint8_t system_id{ 1 };
  std::uint8_t component_id{};
};

inline constexpr Endpoint autopilot_endpoint{ .system_id = 1, .component_id = MAV_COMP_ID_AUTOPILOT1 };
inline constexpr Endpoint companion_endpoint{ .system_id = 1, .component_id = MAV_COMP_ID_ONBOARD_COMPUTER };

// [ms] Time on the boot clock of the autopilot, as a message carries it, from the time of the simulation [s].
auto boot_time_ms(double time) -> std::uint32_t;
// [µs] Time on the boot clock of the autopilot, for the messages that carry microseconds.
auto boot_time_us(double time) -> std::uint64_t;

// The attitude: the yaw and the yaw rate in the map frame, and the gravity terms of base_link (see ImuReading).
struct AttitudeSample
{
  double yaw{};// [rad] counterclockwise from east
  double yaw_rate{};// [rad/s] positive to the left
  double longitudinal_gravity{};// [m/s²]
  double lateral_gravity{};// [m/s²]
  double normal_gravity{ control::standard_gravity };// [m/s²]
};

// The position and the ground velocity of base_link in the map frame.
struct LocalPositionSample
{
  double x{};// [m] east
  double y{};// [m] north
  double velocity_east{};// [m/s]
  double velocity_north{};// [m/s]
};

// What an accelerometer and a gyro read, in the FLU axes of the IMU: the specific force (the acceleration less
// gravity; 1 g up at rest on level ground) and the angular rate.
struct ImuSample
{
  Eigen::Vector3d specific_force{ Eigen::Vector3d::Zero() };// [m/s²]
  Eigen::Vector3d angular_rate{ Eigen::Vector3d::Zero() };// [rad/s]
};

// The servo outputs of the autopilot, −1 to 1: the steering (servo 1, positive to the left) and the throttle (servo 3,
// positive to drive, negative to brake).
struct ServoSample
{
  double steering{};
  double throttle{};
};

// How the navigation filter (EKF3) of the autopilot is, from EKF_STATUS_REPORT. The message calls the ratios variances,
// but ArduPilot sends the square roots of its innovation test ratios: 1 is an innovation at the gate of the filter, and
// the filter rejects a reading above it.
struct FilterStatusSample
{
  double velocity_ratio{};
  double position_ratio{};
  double compass_ratio{};
  bool attitude_good{ false };
  bool velocity_good{ false };// horizontal
  bool position_good{ false };// horizontal, absolute
  bool constant_position{ false };// the filter has no aiding and holds its position
  bool gnss_glitching{ false };
};

// The receiver of the autopilot, from GPS_RAW_INT. An accuracy that the receiver does not state is empty.
struct GnssStatusSample
{
  int fix{ GPS_FIX_TYPE_NO_GPS };// a GPS_FIX_TYPE
  std::optional<double> position_deviation{};// [m] horizontal
  std::optional<double> speed_deviation{};// [m/s]
};

// A time request or its answer (TIMESYNC). A request has the time of the asking side, and zero as the answer.
struct TimeSyncSample
{
  std::int64_t answered_ns{};// [ns] on the clock of the answering side
  std::int64_t asked_ns{};// [ns] on the clock of the asking side
};

// A decoded message: what it carries and the time of its measurement on the boot clock [s].
template<typename Sample> struct Timed
{
  double time{};
  Sample sample{};
};

// Encodes the messages of one endpoint as MAVLink v2 frames, with its own sequence numbers.
class Encoder
{
public:
  explicit Encoder(Endpoint from) : from_{ from } {}

  // A turn rate and speed target for ArduRover in guided mode: SET_POSITION_TARGET_LOCAL_NED in MAV_FRAME_BODY_NED,
  // with the forward velocity and the yaw rate, and position, acceleration and yaw ignored.
  void guided_setpoint(const control::GuidedCommand& command, std::uint32_t time_boot_ms, Bytes& out);
  // The telemetry of the autopilot: a ground rover in guided mode, armed.
  void heartbeat(Bytes& out);
  void attitude(const AttitudeSample& sample, std::uint32_t time_boot_ms, Bytes& out);
  void local_position(const LocalPositionSample& sample, std::uint32_t time_boot_ms, Bytes& out);
  void scaled_imu(const ImuSample& sample, std::uint32_t time_boot_ms, Bytes& out);
  // The distance that the wheels rolled since boot [m], at `time` [s].
  void wheel_distance(double distance, double time, Bytes& out);
  // The steering and the throttle outputs of the autopilot, at `time` [s].
  void servo_output(const ServoSample& sample, double time, Bytes& out);
  void filter_status(const FilterStatusSample& sample, Bytes& out);
  // The receiver, whose last fix was at `fix_time` [s]. The latitude, the longitude and the altitude are zero: the
  // companion takes the position from the filter.
  void gnss_status(const GnssStatusSample& sample, double fix_time, Bytes& out);
  void time_sync(const TimeSyncSample& sample, Bytes& out);

private:
  void append(const mavlink_message_t& message, Bytes& out) const;

  Endpoint from_;
  mavlink_status_t status_{};
};

// Splits a byte stream into MAVLink messages. Each parser keeps its own state.
class Parser
{
public:
  // Appends to `out` each message that `bytes` completes.
  void push(std::span<const std::uint8_t> bytes, std::vector<mavlink_message_t>& out);
  // The count of frames that failed their checksum.
  [[nodiscard]] auto dropped() const -> std::uint64_t { return dropped_; }

private:
  mavlink_message_t partial_{};
  mavlink_status_t status_{};
  std::uint64_t dropped_{};
};

// The guided setpoint as ArduRover reads a turn rate and speed target: a velocity and a yaw rate in a local or body
// frame, with position, acceleration and yaw ignored. Any other message or mask gives nothing.
auto decode_guided_setpoint(const mavlink_message_t& message) -> std::optional<control::GuidedCommand>;

auto decode_attitude(const mavlink_message_t& message) -> std::optional<Timed<AttitudeSample>>;
auto decode_local_position(const mavlink_message_t& message) -> std::optional<Timed<LocalPositionSample>>;
auto decode_scaled_imu(const mavlink_message_t& message) -> std::optional<Timed<ImuSample>>;
// The distance that the first wheel rolled since boot [m].
auto decode_wheel_distance(const mavlink_message_t& message) -> std::optional<Timed<double>>;
auto decode_servo_output(const mavlink_message_t& message) -> std::optional<Timed<ServoSample>>;
// EKF_STATUS_REPORT has no time.
auto decode_filter_status(const mavlink_message_t& message) -> std::optional<FilterStatusSample>;
// The time is that of the last fix.
auto decode_gnss_status(const mavlink_message_t& message) -> std::optional<Timed<GnssStatusSample>>;
auto decode_time_sync(const mavlink_message_t& message) -> std::optional<TimeSyncSample>;

// What the IMU at `mount` reads, from what the navigation filter gives (see MountedImuReading): the gravity terms put
// gravity back into the acceleration.
auto imu_sample(const control::MountedImuReading& reading, const Eigen::Isometry3d& mount) -> ImuSample;
// What the navigation filter gives, from the IMU at `mount` and the attitude: the attitude takes gravity out of the
// specific force.
auto mounted_reading(const ImuSample& sample, const AttitudeSample& attitude, const Eigen::Isometry3d& mount)
  -> control::MountedImuReading;

}// namespace mavlink_link
