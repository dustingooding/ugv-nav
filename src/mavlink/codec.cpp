#include "mavlink_link/codec.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "control/angles.hpp"

namespace mavlink_link {

using control::standard_gravity;
using control::wrap_angle;

namespace {
  constexpr std::uint16_t velocity_and_yaw_rate_mask = POSITION_TARGET_TYPEMASK_X_IGNORE
                                                       | POSITION_TARGET_TYPEMASK_Y_IGNORE
                                                       | POSITION_TARGET_TYPEMASK_Z_IGNORE
                                                       | POSITION_TARGET_TYPEMASK_AX_IGNORE
                                                       | POSITION_TARGET_TYPEMASK_AY_IGNORE
                                                       | POSITION_TARGET_TYPEMASK_AZ_IGNORE
                                                       | POSITION_TARGET_TYPEMASK_YAW_IGNORE;
  constexpr std::uint16_t position_mask =
    POSITION_TARGET_TYPEMASK_X_IGNORE | POSITION_TARGET_TYPEMASK_Y_IGNORE | POSITION_TARGET_TYPEMASK_Z_IGNORE;
  constexpr std::uint16_t acceleration_mask =
    POSITION_TARGET_TYPEMASK_AX_IGNORE | POSITION_TARGET_TYPEMASK_AY_IGNORE | POSITION_TARGET_TYPEMASK_AZ_IGNORE;
  constexpr std::uint16_t velocity_mask =
    POSITION_TARGET_TYPEMASK_VX_IGNORE | POSITION_TARGET_TYPEMASK_VY_IGNORE | POSITION_TARGET_TYPEMASK_VZ_IGNORE;

  constexpr double milli_g = standard_gravity / 1'000.0;// [m/s²]
  constexpr double milliradian = 1e-3;// [rad]
  constexpr double servo_center_us = 1'500.0;
  constexpr double servo_half_range_us = 500.0;

  constexpr double millimeter = 1e-3;// [m], and [m/s] for a speed in mm/s

  // An accuracy as GPS_RAW_INT carries it, where zero is unknown.
  auto to_accuracy(const std::optional<double>& deviation) -> std::uint32_t
  {
    return deviation ? static_cast<std::uint32_t>(std::max(1.0, std::round(*deviation / millimeter))) : 0U;
  }
  auto from_accuracy(std::uint32_t accuracy) -> std::optional<double>
  {
    return accuracy > 0U ? std::optional{ accuracy * millimeter } : std::nullopt;
  }

  // FLU to FRD and back: y and z change sign.
  auto flipped(const Eigen::Vector3d& vector) -> Eigen::Vector3d { return { vector.x(), -vector.y(), -vector.z() }; }

  auto to_int16(double value) -> std::int16_t
  {
    return static_cast<std::int16_t>(std::clamp(std::round(value), -32'768.0, 32'767.0));
  }

  // Yaw in the map frame (counterclockwise from east) to NED (clockwise from north), and back: the same formula.
  auto other_yaw(double yaw) -> double { return wrap_angle(std::numbers::pi / 2.0 - yaw); }

  // The gravity of base_link in its own FLU axes: the pull along the body, across it, and the normal load downward.
  auto gravity_in_base_link(double longitudinal, double lateral, double normal) -> Eigen::Vector3d
  {
    return { longitudinal, lateral, -normal };
  }
}// namespace

auto boot_time_ms(double time) -> std::uint32_t { return static_cast<std::uint32_t>(std::llround(time * 1e3)); }

auto boot_time_us(double time) -> std::uint64_t { return static_cast<std::uint64_t>(std::llround(time * 1e6)); }

void Encoder::append(const mavlink_message_t& message, Bytes& out) const
{
  std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> buffer{};
  const auto length = mavlink_msg_to_send_buffer(buffer.data(), &message);
  out.insert(out.end(), buffer.begin(), buffer.begin() + length);
}

void Encoder::guided_setpoint(const control::GuidedCommand& command, std::uint32_t time_boot_ms, Bytes& out)
{
  mavlink_set_position_target_local_ned_t target{};
  target.time_boot_ms = time_boot_ms;
  target.target_system = autopilot_endpoint.system_id;
  target.target_component = autopilot_endpoint.component_id;
  target.coordinate_frame = MAV_FRAME_BODY_NED;
  target.type_mask = velocity_and_yaw_rate_mask;
  target.vx = static_cast<float>(command.speed);
  target.yaw_rate = static_cast<float>(-command.yaw_rate);
  mavlink_message_t message{};
  mavlink_msg_set_position_target_local_ned_encode_status(
    from_.system_id, from_.component_id, &status_, &message, &target);
  append(message, out);
}

void Encoder::heartbeat(Bytes& out)
{
  mavlink_heartbeat_t heartbeat{};
  heartbeat.type = MAV_TYPE_GROUND_ROVER;
  heartbeat.autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA;
  heartbeat.base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_GUIDED_ENABLED | MAV_MODE_FLAG_SAFETY_ARMED;
  heartbeat.custom_mode = ROVER_MODE_GUIDED;
  heartbeat.system_status = MAV_STATE_ACTIVE;
  heartbeat.mavlink_version = 3;
  mavlink_message_t message{};
  mavlink_msg_heartbeat_encode_status(from_.system_id, from_.component_id, &status_, &message, &heartbeat);
  append(message, out);
}

void Encoder::attitude(const AttitudeSample& sample, std::uint32_t time_boot_ms, Bytes& out)
{
  mavlink_attitude_t attitude{};
  attitude.time_boot_ms = time_boot_ms;
  const double planar = std::hypot(sample.lateral_gravity, sample.normal_gravity);
  attitude.pitch = static_cast<float>(std::atan2(-sample.longitudinal_gravity, planar));
  attitude.roll = static_cast<float>(std::atan2(-sample.lateral_gravity, sample.normal_gravity));
  attitude.yaw = static_cast<float>(other_yaw(sample.yaw));
  attitude.yawspeed = static_cast<float>(-sample.yaw_rate);
  mavlink_message_t message{};
  mavlink_msg_attitude_encode_status(from_.system_id, from_.component_id, &status_, &message, &attitude);
  append(message, out);
}

void Encoder::local_position(const LocalPositionSample& sample, std::uint32_t time_boot_ms, Bytes& out)
{
  mavlink_local_position_ned_t position{};
  position.time_boot_ms = time_boot_ms;
  position.x = static_cast<float>(sample.y);
  position.y = static_cast<float>(sample.x);
  position.vx = static_cast<float>(sample.velocity_north);
  position.vy = static_cast<float>(sample.velocity_east);
  mavlink_message_t message{};
  mavlink_msg_local_position_ned_encode_status(from_.system_id, from_.component_id, &status_, &message, &position);
  append(message, out);
}

void Encoder::scaled_imu(const ImuSample& sample, std::uint32_t time_boot_ms, Bytes& out)
{
  const Eigen::Vector3d force = flipped(sample.specific_force) / milli_g;
  const Eigen::Vector3d rate = flipped(sample.angular_rate) / milliradian;
  mavlink_scaled_imu_t imu{};
  imu.time_boot_ms = time_boot_ms;
  imu.xacc = to_int16(force.x());
  imu.yacc = to_int16(force.y());
  imu.zacc = to_int16(force.z());
  imu.xgyro = to_int16(rate.x());
  imu.ygyro = to_int16(rate.y());
  imu.zgyro = to_int16(rate.z());
  mavlink_message_t message{};
  mavlink_msg_scaled_imu_encode_status(from_.system_id, from_.component_id, &status_, &message, &imu);
  append(message, out);
}

void Encoder::wheel_distance(double distance, double time, Bytes& out)
{
  mavlink_wheel_distance_t wheels{};
  wheels.time_usec = boot_time_us(time);
  wheels.count = 1;
  wheels.distance[0] = distance;
  mavlink_message_t message{};
  mavlink_msg_wheel_distance_encode_status(from_.system_id, from_.component_id, &status_, &message, &wheels);
  append(message, out);
}

void Encoder::servo_output(const ServoSample& sample, double time, Bytes& out)
{
  mavlink_servo_output_raw_t servos{};
  servos.time_usec = static_cast<std::uint32_t>(boot_time_us(time));
  // ArduRover steers right for a pulse above the center, and drives forward for a throttle pulse above it.
  servos.servo1_raw =
    static_cast<std::uint16_t>(std::lround(servo_center_us - servo_half_range_us * sample.steering));
  servos.servo3_raw =
    static_cast<std::uint16_t>(std::lround(servo_center_us + servo_half_range_us * sample.throttle));
  mavlink_message_t message{};
  mavlink_msg_servo_output_raw_encode_status(from_.system_id, from_.component_id, &status_, &message, &servos);
  append(message, out);
}

void Encoder::filter_status(const FilterStatusSample& sample, Bytes& out)
{
  mavlink_ekf_status_report_t report{};
  report.velocity_variance = static_cast<float>(sample.velocity_ratio);
  report.pos_horiz_variance = static_cast<float>(sample.position_ratio);
  report.compass_variance = static_cast<float>(sample.compass_ratio);
  const auto flag = [](bool set, int bit) { return set ? bit : 0; };
  report.flags = static_cast<std::uint16_t>(
    flag(sample.attitude_good, EKF_ATTITUDE) | flag(sample.velocity_good, EKF_VELOCITY_HORIZ)
    | flag(sample.position_good, EKF_POS_HORIZ_REL | EKF_POS_HORIZ_ABS)
    | flag(sample.constant_position, EKF_CONST_POS_MODE) | flag(sample.gnss_glitching, EKF_GPS_GLITCHING));
  mavlink_message_t message{};
  mavlink_msg_ekf_status_report_encode_status(from_.system_id, from_.component_id, &status_, &message, &report);
  append(message, out);
}

void Encoder::gnss_status(const GnssStatusSample& sample, double fix_time, Bytes& out)
{
  mavlink_gps_raw_int_t receiver{};
  receiver.time_usec = boot_time_us(fix_time);
  receiver.fix_type = static_cast<std::uint8_t>(sample.fix);
  receiver.eph = UINT16_MAX;
  receiver.epv = UINT16_MAX;
  receiver.vel = UINT16_MAX;
  receiver.cog = UINT16_MAX;
  receiver.satellites_visible = UINT8_MAX;
  receiver.h_acc = to_accuracy(sample.position_deviation);
  receiver.vel_acc = to_accuracy(sample.speed_deviation);
  mavlink_message_t message{};
  mavlink_msg_gps_raw_int_encode_status(from_.system_id, from_.component_id, &status_, &message, &receiver);
  append(message, out);
}

void Encoder::time_sync(const TimeSyncSample& sample, Bytes& out)
{
  mavlink_timesync_t sync{};
  sync.tc1 = sample.answered_ns;
  sync.ts1 = sample.asked_ns;
  mavlink_message_t message{};
  mavlink_msg_timesync_encode_status(from_.system_id, from_.component_id, &status_, &message, &sync);
  append(message, out);
}

void Parser::push(std::span<const std::uint8_t> bytes, std::vector<mavlink_message_t>& out)
{
  for (const auto byte : bytes) {
    mavlink_message_t message{};
    mavlink_status_t status{};
    const auto result = mavlink_frame_char_buffer(&partial_, &status_, byte, &message, &status);
    if (result == MAVLINK_FRAMING_OK) {
      out.push_back(message);
    } else if (result == MAVLINK_FRAMING_BAD_CRC or result == MAVLINK_FRAMING_BAD_SIGNATURE) {
      ++dropped_;
    }
  }
}

auto decode_guided_setpoint(const mavlink_message_t& message) -> std::optional<control::GuidedCommand>
{
  if (message.msgid != MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED) { return std::nullopt; }
  mavlink_set_position_target_local_ned_t target{};
  mavlink_msg_set_position_target_local_ned_decode(&message, &target);
  const bool frame_known = target.coordinate_frame == MAV_FRAME_LOCAL_NED
                           or target.coordinate_frame == MAV_FRAME_LOCAL_OFFSET_NED
                           or target.coordinate_frame == MAV_FRAME_BODY_NED
                           or target.coordinate_frame == MAV_FRAME_BODY_OFFSET_NED;
  const auto mask = target.type_mask;
  const bool position_ignored = (mask & position_mask) == position_mask;
  const bool acceleration_ignored = (mask & acceleration_mask) == acceleration_mask;
  const bool velocity_used = (mask & velocity_mask) == 0;
  const bool yaw_ignored = (mask & POSITION_TARGET_TYPEMASK_YAW_IGNORE) != 0;
  const bool yaw_rate_used = (mask & POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE) == 0;
  if (not frame_known or not position_ignored or not acceleration_ignored or not velocity_used or not yaw_ignored
      or not yaw_rate_used) {
    return std::nullopt;
  }
  // ArduRover takes the magnitude of the planar velocity, with the direction of vx.
  const double magnitude = std::hypot(target.vx, target.vy);
  return control::GuidedCommand{ .speed = target.vx < 0.0F ? -magnitude : magnitude,
    .yaw_rate = -static_cast<double>(target.yaw_rate) };
}

auto decode_attitude(const mavlink_message_t& message) -> std::optional<Timed<AttitudeSample>>
{
  if (message.msgid != MAVLINK_MSG_ID_ATTITUDE) { return std::nullopt; }
  mavlink_attitude_t attitude{};
  mavlink_msg_attitude_decode(&message, &attitude);
  const double roll = attitude.roll;
  const double pitch = attitude.pitch;
  return Timed<AttitudeSample>{ .time = attitude.time_boot_ms * 1e-3,
    .sample = { .yaw = other_yaw(attitude.yaw),
      .yaw_rate = -static_cast<double>(attitude.yawspeed),
      .longitudinal_gravity = -standard_gravity * std::sin(pitch),
      .lateral_gravity = -standard_gravity * std::sin(roll) * std::cos(pitch),
      .normal_gravity = standard_gravity * std::cos(roll) * std::cos(pitch) } };
}

auto decode_local_position(const mavlink_message_t& message) -> std::optional<Timed<LocalPositionSample>>
{
  if (message.msgid != MAVLINK_MSG_ID_LOCAL_POSITION_NED) { return std::nullopt; }
  mavlink_local_position_ned_t position{};
  mavlink_msg_local_position_ned_decode(&message, &position);
  return Timed<LocalPositionSample>{ .time = position.time_boot_ms * 1e-3,
    .sample = { .x = position.y, .y = position.x, .velocity_east = position.vy, .velocity_north = position.vx } };
}

auto decode_scaled_imu(const mavlink_message_t& message) -> std::optional<Timed<ImuSample>>
{
  if (message.msgid != MAVLINK_MSG_ID_SCALED_IMU) { return std::nullopt; }
  mavlink_scaled_imu_t imu{};
  mavlink_msg_scaled_imu_decode(&message, &imu);
  const Eigen::Vector3d force{ imu.xacc * milli_g, imu.yacc * milli_g, imu.zacc * milli_g };
  const Eigen::Vector3d rate{ imu.xgyro * milliradian, imu.ygyro * milliradian, imu.zgyro * milliradian };
  return Timed<ImuSample>{ .time = imu.time_boot_ms * 1e-3,
    .sample = { .specific_force = flipped(force), .angular_rate = flipped(rate) } };
}

auto decode_wheel_distance(const mavlink_message_t& message) -> std::optional<Timed<double>>
{
  if (message.msgid != MAVLINK_MSG_ID_WHEEL_DISTANCE) { return std::nullopt; }
  mavlink_wheel_distance_t wheels{};
  mavlink_msg_wheel_distance_decode(&message, &wheels);
  if (wheels.count < 1) { return std::nullopt; }
  return Timed<double>{ .time = static_cast<double>(wheels.time_usec) * 1e-6, .sample = wheels.distance[0] };
}

auto decode_servo_output(const mavlink_message_t& message) -> std::optional<Timed<ServoSample>>
{
  if (message.msgid != MAVLINK_MSG_ID_SERVO_OUTPUT_RAW) { return std::nullopt; }
  mavlink_servo_output_raw_t servos{};
  mavlink_msg_servo_output_raw_decode(&message, &servos);
  return Timed<ServoSample>{ .time = servos.time_usec * 1e-6,
    .sample = { .steering = (servo_center_us - servos.servo1_raw) / servo_half_range_us,
      .throttle = (servos.servo3_raw - servo_center_us) / servo_half_range_us } };
}

auto decode_filter_status(const mavlink_message_t& message) -> std::optional<FilterStatusSample>
{
  if (message.msgid != MAVLINK_MSG_ID_EKF_STATUS_REPORT) { return std::nullopt; }
  mavlink_ekf_status_report_t report{};
  mavlink_msg_ekf_status_report_decode(&message, &report);
  const auto has = [&](int bit) { return (report.flags & bit) != 0; };
  return FilterStatusSample{ .velocity_ratio = report.velocity_variance,
    .position_ratio = report.pos_horiz_variance,
    .compass_ratio = report.compass_variance,
    .attitude_good = has(EKF_ATTITUDE),
    .velocity_good = has(EKF_VELOCITY_HORIZ),
    .position_good = has(EKF_POS_HORIZ_ABS),
    .constant_position = has(EKF_CONST_POS_MODE),
    .gnss_glitching = has(EKF_GPS_GLITCHING) };
}

auto decode_gnss_status(const mavlink_message_t& message) -> std::optional<Timed<GnssStatusSample>>
{
  if (message.msgid != MAVLINK_MSG_ID_GPS_RAW_INT) { return std::nullopt; }
  mavlink_gps_raw_int_t receiver{};
  mavlink_msg_gps_raw_int_decode(&message, &receiver);
  return Timed<GnssStatusSample>{ .time = static_cast<double>(receiver.time_usec) * 1e-6,
    .sample = { .fix = receiver.fix_type,
      .position_deviation = from_accuracy(receiver.h_acc),
      .speed_deviation = from_accuracy(receiver.vel_acc) } };
}

auto decode_time_sync(const mavlink_message_t& message) -> std::optional<TimeSyncSample>
{
  if (message.msgid != MAVLINK_MSG_ID_TIMESYNC) { return std::nullopt; }
  mavlink_timesync_t sync{};
  mavlink_msg_timesync_decode(&message, &sync);
  return TimeSyncSample{ .answered_ns = sync.tc1, .asked_ns = sync.ts1 };
}

auto imu_sample(const control::MountedImuReading& reading, const Eigen::Isometry3d& mount) -> ImuSample
{
  const Eigen::Vector3d gravity = mount.linear().transpose()
                                  * gravity_in_base_link(
                                    reading.longitudinal_gravity, reading.lateral_gravity, reading.normal_gravity);
  return ImuSample{ .specific_force = reading.acceleration - gravity, .angular_rate = reading.angular_rate };
}

auto mounted_reading(const ImuSample& sample, const AttitudeSample& attitude, const Eigen::Isometry3d& mount)
  -> control::MountedImuReading
{
  const Eigen::Vector3d gravity =
    mount.linear().transpose()
    * gravity_in_base_link(attitude.longitudinal_gravity, attitude.lateral_gravity, attitude.normal_gravity);
  return control::MountedImuReading{ .acceleration = sample.specific_force + gravity,
    .angular_rate = sample.angular_rate,
    .longitudinal_gravity = attitude.longitudinal_gravity,
    .lateral_gravity = attitude.lateral_gravity,
    .normal_gravity = attitude.normal_gravity };
}

}// namespace mavlink_link
