#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <optional>
#include <vector>

#include "mavlink_link/codec.hpp"

using Catch::Approx;
using mavlink_link::Bytes;
using mavlink_link::Encoder;
using mavlink_link::Parser;

namespace {
auto parse_all(const Bytes& bytes) -> std::vector<mavlink_message_t>
{
  Parser parser;
  std::vector<mavlink_message_t> messages;
  parser.push(bytes, messages);
  return messages;
}

auto single_message(const Bytes& bytes) -> mavlink_message_t
{
  const auto messages = parse_all(bytes);
  REQUIRE(messages.size() == 1);
  return messages.front();
}
}// namespace

TEST_CASE("The guided setpoint is a body-frame velocity and yaw-rate target: ArduRover reads a turn rate and a speed")
{
  Encoder companion{ mavlink_link::companion_endpoint };
  Bytes bytes;

  companion.guided_setpoint({ .speed = 3.0, .yaw_rate = 0.5 }, 1'234, bytes);
  const auto message = single_message(bytes);

  REQUIRE(message.msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED);
  mavlink_set_position_target_local_ned_t target{};
  mavlink_msg_set_position_target_local_ned_decode(&message, &target);
  CHECK(target.coordinate_frame == MAV_FRAME_BODY_NED);
  CHECK(target.target_system == mavlink_link::autopilot_endpoint.system_id);
  CHECK(target.target_component == mavlink_link::autopilot_endpoint.component_id);
  CHECK(target.time_boot_ms == 1'234);
  const auto ignored = POSITION_TARGET_TYPEMASK_X_IGNORE | POSITION_TARGET_TYPEMASK_Y_IGNORE
                       | POSITION_TARGET_TYPEMASK_Z_IGNORE | POSITION_TARGET_TYPEMASK_AX_IGNORE
                       | POSITION_TARGET_TYPEMASK_AY_IGNORE | POSITION_TARGET_TYPEMASK_AZ_IGNORE
                       | POSITION_TARGET_TYPEMASK_YAW_IGNORE;
  CHECK(target.type_mask == ignored);
  CHECK(target.vx == Approx(3.0));
  CHECK(target.vy == Approx(0.0));
  CHECK(target.yaw_rate == Approx(-0.5));// clockwise positive in MAVLink
}

TEST_CASE("The autopilot reads back the speed and the yaw rate of a guided setpoint")
{
  Encoder companion{ mavlink_link::companion_endpoint };
  Bytes bytes;
  companion.guided_setpoint({ .speed = -1.5, .yaw_rate = -0.25 }, 0, bytes);

  const auto command = mavlink_link::decode_guided_setpoint(single_message(bytes));

  REQUIRE(command.has_value());
  CHECK(command->speed == Approx(-1.5));
  CHECK(command->yaw_rate == Approx(-0.25));
}

TEST_CASE("The autopilot does not take a position target or a target with acceleration as a turn rate and speed")
{
  mavlink_message_t message{};
  mavlink_status_t status{};
  const auto velocity_and_yaw_rate = static_cast<std::uint16_t>(
    POSITION_TARGET_TYPEMASK_X_IGNORE | POSITION_TARGET_TYPEMASK_Y_IGNORE | POSITION_TARGET_TYPEMASK_Z_IGNORE
    | POSITION_TARGET_TYPEMASK_AX_IGNORE | POSITION_TARGET_TYPEMASK_AY_IGNORE | POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | POSITION_TARGET_TYPEMASK_YAW_IGNORE);
  const auto pack = [&](std::uint16_t type_mask) {
    mavlink_msg_set_position_target_local_ned_pack_status(
      1, MAV_COMP_ID_ONBOARD_COMPUTER, &status, &message, 0, 1, 1, MAV_FRAME_BODY_NED, type_mask, 0, 0, 0, 2, 0, 0, 0,
      0, 0, 0, 0.1F);
    return message;
  };

  CHECK(mavlink_link::decode_guided_setpoint(pack(velocity_and_yaw_rate)).has_value());
  CHECK_FALSE(
    mavlink_link::decode_guided_setpoint(pack(velocity_and_yaw_rate bitand ~POSITION_TARGET_TYPEMASK_X_IGNORE))
      .has_value());
  CHECK_FALSE(
    mavlink_link::decode_guided_setpoint(pack(velocity_and_yaw_rate bitand ~POSITION_TARGET_TYPEMASK_AX_IGNORE))
      .has_value());
}

TEST_CASE("The attitude goes from the map frame to NED and back")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  Bytes bytes;
  // Facing 30° north of east, turning left, nose up on a climb, right side low.
  const mavlink_link::AttitudeSample sample{ .yaw = std::numbers::pi / 6.0,
    .yaw_rate = 0.3,
    .longitudinal_gravity = -1.0,
    .lateral_gravity = -0.5,
    .normal_gravity = std::sqrt(9.80665 * 9.80665 - 1.25) };

  autopilot.attitude(sample, 20, bytes);
  const auto message = single_message(bytes);

  mavlink_attitude_t raw{};
  mavlink_msg_attitude_decode(&message, &raw);
  CHECK(raw.yaw == Approx(std::numbers::pi / 3.0));// clockwise from north
  CHECK(raw.yawspeed == Approx(-0.3));
  CHECK(raw.pitch > 0.0F);// nose up
  CHECK(raw.roll > 0.0F);// right side down
  const auto decoded = mavlink_link::decode_attitude(message);
  REQUIRE(decoded.has_value());
  CHECK(decoded->time == Approx(0.020));
  CHECK(decoded->sample.yaw == Approx(sample.yaw).margin(1e-6));
  CHECK(decoded->sample.yaw_rate == Approx(sample.yaw_rate).margin(1e-6));
  CHECK(decoded->sample.longitudinal_gravity == Approx(sample.longitudinal_gravity).margin(1e-5));
  CHECK(decoded->sample.lateral_gravity == Approx(sample.lateral_gravity).margin(1e-5));
  CHECK(decoded->sample.normal_gravity == Approx(sample.normal_gravity).margin(1e-5));
}

TEST_CASE("The local position goes from the map frame (east, north) to NED (north, east) and back")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  Bytes bytes;

  autopilot.local_position({ .x = 10.0, .y = 20.0, .velocity_east = 3.0, .velocity_north = -1.0 }, 1'000, bytes);
  const auto message = single_message(bytes);

  mavlink_local_position_ned_t raw{};
  mavlink_msg_local_position_ned_decode(&message, &raw);
  CHECK(raw.x == Approx(20.0));
  CHECK(raw.y == Approx(10.0));
  CHECK(raw.vx == Approx(-1.0));
  CHECK(raw.vy == Approx(3.0));
  const auto decoded = mavlink_link::decode_local_position(message);
  REQUIRE(decoded.has_value());
  CHECK(decoded->time == Approx(1.0));
  CHECK(decoded->sample.x == Approx(10.0));
  CHECK(decoded->sample.y == Approx(20.0));
  CHECK(decoded->sample.velocity_east == Approx(3.0));
  CHECK(decoded->sample.velocity_north == Approx(-1.0));
}

TEST_CASE("The scaled IMU carries the specific force in milli-g and the rate in mrad/s, in the FRD axes of the IMU")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  Bytes bytes;
  // At rest and level, an accelerometer reads 1 g up. A left turn is a positive rate about the up axis.
  const mavlink_link::ImuSample sample{ .specific_force = Eigen::Vector3d{ 0.5, -0.2, 9.80665 },
    .angular_rate = Eigen::Vector3d{ 0.0, 0.0, 0.4 } };

  autopilot.scaled_imu(sample, 40, bytes);
  const auto message = single_message(bytes);

  mavlink_scaled_imu_t raw{};
  mavlink_msg_scaled_imu_decode(&message, &raw);
  CHECK(raw.zacc == -1'000);
  CHECK(raw.yacc == 20);
  CHECK(raw.xacc == 51);
  CHECK(raw.zgyro == -400);
  const auto decoded = mavlink_link::decode_scaled_imu(message);
  REQUIRE(decoded.has_value());
  CHECK(decoded->time == Approx(0.040));
  // Quantized to 1 milli-g and 1 mrad/s.
  CHECK(decoded->sample.specific_force.x() == Approx(0.5).margin(0.01));
  CHECK(decoded->sample.specific_force.y() == Approx(-0.2).margin(0.01));
  CHECK(decoded->sample.specific_force.z() == Approx(9.80665).margin(0.01));
  CHECK(decoded->sample.angular_rate.z() == Approx(0.4).margin(0.001));
}

TEST_CASE("The companion takes the gravity out of the specific force with the attitude, and gets the IMU reading back")
{
  const control::MountedImuReading reading{ .acceleration = Eigen::Vector3d{ 1.0, 0.3, 0.0 },
    .angular_rate = Eigen::Vector3d{ 0.0, 0.0, 0.2 },
    .longitudinal_gravity = -1.2,
    .lateral_gravity = 0.4,
    .normal_gravity = std::sqrt(9.80665 * 9.80665 - 1.44 - 0.16) };
  const Eigen::Isometry3d mount = control::pose_at(0.3, 0.0, 0.3);

  const auto sample = mavlink_link::imu_sample(reading, mount);
  const auto attitude = mavlink_link::AttitudeSample{ .yaw = 0.0,
    .yaw_rate = 0.2,
    .longitudinal_gravity = reading.longitudinal_gravity,
    .lateral_gravity = reading.lateral_gravity,
    .normal_gravity = reading.normal_gravity };
  const auto back = mavlink_link::mounted_reading(sample, attitude, mount);

  CHECK(back.acceleration.isApprox(reading.acceleration, 1e-9));
  CHECK(back.angular_rate.isApprox(reading.angular_rate, 1e-9));
  CHECK(back.longitudinal_gravity == Approx(reading.longitudinal_gravity));
  CHECK(back.lateral_gravity == Approx(reading.lateral_gravity));
  CHECK(back.normal_gravity == Approx(reading.normal_gravity));
}

TEST_CASE("The wheel distance and the steering and throttle servo outputs go to MAVLink and back")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  Bytes bytes;

  autopilot.wheel_distance(123.456, 2.5, bytes);
  autopilot.servo_output({ .steering = 0.4, .throttle = -0.6 }, 2.5, bytes);
  const auto messages = parse_all(bytes);

  REQUIRE(messages.size() == 2);
  const auto wheel = mavlink_link::decode_wheel_distance(messages[0]);
  REQUIRE(wheel.has_value());
  CHECK(wheel->time == Approx(2.5));
  CHECK(wheel->sample == Approx(123.456));
  mavlink_servo_output_raw_t raw{};
  mavlink_msg_servo_output_raw_decode(&messages[1], &raw);
  CHECK(raw.servo1_raw == 1'300);// ArduRover steers right for a higher pulse
  CHECK(raw.servo3_raw == 1'200);// and brakes for a lower throttle pulse
  const auto servos = mavlink_link::decode_servo_output(messages[1]);
  REQUIRE(servos.has_value());
  CHECK(servos->sample.steering == Approx(0.4));
  CHECK(servos->sample.throttle == Approx(-0.6));
}

TEST_CASE("The parser finds every message in a stream that arrives in pieces, and drops a message with a bad checksum")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  Bytes bytes;
  autopilot.heartbeat(bytes);
  autopilot.wheel_distance(1.0, 0.1, bytes);
  const auto second_start = bytes.size();
  autopilot.wheel_distance(2.0, 0.2, bytes);
  autopilot.wheel_distance(3.0, 0.3, bytes);

  Parser whole_stream;
  std::vector<mavlink_message_t> messages;
  for (std::size_t start = 0; start < bytes.size(); start += 7) {
    const auto count = std::min<std::size_t>(7, bytes.size() - start);
    whole_stream.push(std::span{ bytes }.subspan(start, count), messages);
  }
  CHECK(messages.size() == 4);
  CHECK(messages[0].msgid == MAVLINK_MSG_ID_HEARTBEAT);
  CHECK(messages[1].seq + 1 == messages[2].seq);

  auto corrupted = bytes;
  corrupted[second_start + 12] ^= 0xFF;
  Parser parser;
  std::vector<mavlink_message_t> survivors;
  parser.push(corrupted, survivors);
  CHECK(survivors.size() == 3);
  CHECK(parser.dropped() == 1);
}

TEST_CASE("The status of the autopilot's filter goes to MAVLink and back")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  Bytes bytes;
  autopilot.filter_status({ .velocity_ratio = 0.1,
                            .position_ratio = 0.2,
                            .compass_ratio = 0.3,
                            .attitude_good = true,
                            .velocity_good = true,
                            .position_good = false,
                            .constant_position = true,
                            .gnss_glitching = true },
    bytes);

  const auto message = single_message(bytes);
  const auto status = mavlink_link::decode_filter_status(message);
  REQUIRE(status.has_value());
  CHECK(status->velocity_ratio == Approx(0.1));
  CHECK(status->position_ratio == Approx(0.2));
  CHECK(status->compass_ratio == Approx(0.3));
  CHECK(status->attitude_good);
  CHECK(status->velocity_good);
  CHECK_FALSE(status->position_good);
  CHECK(status->constant_position);
  CHECK(status->gnss_glitching);
}

TEST_CASE("The status of the receiver goes to MAVLink and back, and an accuracy of zero is an unknown one")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  Bytes bytes;
  autopilot.gnss_status(
    { .fix = GPS_FIX_TYPE_RTK_FIXED, .position_deviation = 0.014, .speed_deviation = std::nullopt }, 12.5, bytes);

  const auto status = mavlink_link::decode_gnss_status(single_message(bytes));
  REQUIRE(status.has_value());
  CHECK(status->time == Approx(12.5));
  CHECK(status->sample.fix == GPS_FIX_TYPE_RTK_FIXED);
  REQUIRE(status->sample.position_deviation.has_value());
  CHECK(*status->sample.position_deviation == Approx(0.014));
  CHECK_FALSE(status->sample.speed_deviation.has_value());
}

TEST_CASE("A time request and its answer go to MAVLink and back")
{
  Encoder companion{ mavlink_link::companion_endpoint };
  Bytes bytes;
  companion.time_sync({ .answered_ns = 18'000'000'001, .asked_ns = 1'000'000'003 }, bytes);

  const auto sync = mavlink_link::decode_time_sync(single_message(bytes));
  REQUIRE(sync.has_value());
  CHECK(sync->answered_ns == 18'000'000'001);
  CHECK(sync->asked_ns == 1'000'000'003);
}
