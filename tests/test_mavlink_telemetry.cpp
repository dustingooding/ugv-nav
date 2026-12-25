#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <map>
#include <numbers>

#include "mavlink_link/codec.hpp"
#include "mavlink_link/telemetry_receiver.hpp"
#include "sim/autopilot_telemetry.hpp"

using Catch::Approx;
using mavlink_link::Bytes;
using mavlink_link::Encoder;
using mavlink_link::TelemetryReceiver;

namespace {
const Eigen::Isometry3d level_mount = control::pose_at(0.3, 0.0, 0.3);
}

TEST_CASE("The companion has no state until both the position and the attitude arrive")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  TelemetryReceiver receiver{ level_mount };
  Bytes bytes;

  autopilot.local_position({ .x = 1.0, .y = 2.0 }, 100, bytes);
  receiver.receive(bytes);
  CHECK_FALSE(receiver.measurement().state.has_value());

  bytes.clear();
  autopilot.attitude({ .yaw = 0.5 }, 100, bytes);
  receiver.receive(bytes);
  CHECK(receiver.measurement().state.has_value());
}

TEST_CASE("The companion takes the position, the heading and the signed speed along the heading from the telemetry")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  TelemetryReceiver receiver{ level_mount };
  Bytes bytes;
  const double heading = std::numbers::pi / 6.0;

  autopilot.attitude({ .yaw = heading, .yaw_rate = 0.1 }, 980, bytes);
  // Reversing at 2 m/s.
  autopilot.local_position(
    { .x = 5.0, .y = -3.0, .velocity_east = -2.0 * std::cos(heading), .velocity_north = -2.0 * std::sin(heading) },
    1'000,
    bytes);
  receiver.receive(bytes);
  const auto measurement = receiver.measurement();

  REQUIRE(measurement.state.has_value());
  CHECK(measurement.state->x == Approx(5.0));
  CHECK(measurement.state->y == Approx(-3.0));
  CHECK(measurement.state->yaw == Approx(heading).margin(1e-6));
  CHECK(measurement.state->speed == Approx(-2.0).margin(1e-6));
  CHECK(measurement.measured_at == Approx(1.0));
}

TEST_CASE("The companion measures the wheel speed from the change of the wheel distance between two messages")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  TelemetryReceiver receiver{ level_mount };
  Bytes bytes;

  autopilot.wheel_distance(10.0, 1.0, bytes);
  receiver.receive(bytes);
  CHECK_FALSE(receiver.measurement().wheel_speed.has_value());

  bytes.clear();
  autopilot.wheel_distance(10.3, 1.1, bytes);
  receiver.receive(bytes);
  REQUIRE(receiver.measurement().wheel_speed.has_value());
  CHECK(*receiver.measurement().wheel_speed == Approx(3.0));
}

TEST_CASE("The companion removes gravity from the IMU with the attitude and filters the yaw acceleration from the gyro")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  TelemetryReceiver receiver{ level_mount };
  Bytes bytes;
  const mavlink_link::AttitudeSample level{ .yaw = 0.0 };

  autopilot.attitude(level, 0, bytes);
  autopilot.scaled_imu({ .specific_force = Eigen::Vector3d{ 1.0, 0.0, control::standard_gravity },
                         .angular_rate = Eigen::Vector3d{ 0.0, 0.0, 0.0 } },
    0,
    bytes);
  receiver.receive(bytes);
  REQUIRE(receiver.measurement().imu.has_value());
  CHECK(receiver.measurement().imu->acceleration.x() == Approx(1.0).margin(0.01));
  CHECK(receiver.measurement().imu->acceleration.z() == Approx(0.0).margin(0.01));

  // The yaw rate rises at 1 rad/s² over 0.2 s of 50 Hz samples.
  for (int sample = 1; sample <= 10; ++sample) {
    bytes.clear();
    const double time = 0.02 * sample;
    autopilot.scaled_imu({ .specific_force = Eigen::Vector3d{ 0.0, 0.0, control::standard_gravity },
                           .angular_rate = Eigen::Vector3d{ 0.0, 0.0, time } },
      mavlink_link::boot_time_ms(time),
      bytes);
    receiver.receive(bytes);
  }
  CHECK(receiver.measurement().yaw_acceleration > 0.3);
  CHECK(receiver.measurement().yaw_acceleration < 1.1);
}

TEST_CASE("The companion reads the steering and the throttle outputs of the autopilot from its servos")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  TelemetryReceiver receiver{ level_mount };
  Bytes bytes;

  autopilot.servo_output({ .steering = -0.5, .throttle = 0.25 }, 2.0, bytes);
  receiver.receive(bytes);

  REQUIRE(receiver.measurement().steering.has_value());
  CHECK(*receiver.measurement().steering == Approx(-0.5));
  REQUIRE(receiver.measurement().throttle.has_value());
  CHECK(*receiver.measurement().throttle == Approx(0.25));
}

TEST_CASE("The autopilot streams each telemetry message at its rate, stamped with the time of its sample")
{
  sim::AutopilotTelemetry telemetry{ sim::TelemetryRates{}, level_mount };
  mavlink_link::Parser parser;
  std::vector<mavlink_message_t> messages;
  const double physics_step = 0.01;

  for (int step = 0; step < 100; ++step) {
    const double time = step * physics_step;
    Bytes bytes;
    telemetry.publish(time,
      { .measured_at = time,
        .state = { .x = time, .y = 0.0, .yaw = 0.0, .speed = 1.0 },
        .imu = control::MountedImuReading{},
        .wheel_distance = time,
        .steering = 0.0 },
      bytes);
    parser.push(bytes, messages);
  }

  std::map<std::uint32_t, int> counts;
  for (const auto& message : messages) { ++counts[message.msgid]; }
  CHECK(counts[MAVLINK_MSG_ID_HEARTBEAT] == 1);
  CHECK(counts[MAVLINK_MSG_ID_ATTITUDE] == 40);
  CHECK(counts[MAVLINK_MSG_ID_SCALED_IMU] == 40);
  CHECK(counts[MAVLINK_MSG_ID_LOCAL_POSITION_NED] == 25);
  CHECK(counts[MAVLINK_MSG_ID_WHEEL_DISTANCE] == 10);
  CHECK(counts[MAVLINK_MSG_ID_SERVO_OUTPUT_RAW] == 10);
  for (const auto& message : messages) {
    if (const auto position = mavlink_link::decode_local_position(message)) {
      CHECK(position->sample.x == Approx(position->time).margin(1e-6));
    }
  }
}

TEST_CASE("The simulated autopilot stamps its telemetry on its own clock")
{
  sim::AutopilotTelemetry telemetry{ sim::TelemetryRates{}, level_mount, { .offset = 18.0, .rate_error_ppm = 100.0 } };
  mavlink_link::Parser parser;
  std::vector<mavlink_message_t> messages;
  Bytes bytes;
  telemetry.publish(100.0, { .measured_at = 100.0 }, bytes);
  parser.push(bytes, messages);

  int positions = 0;
  for (const auto& message : messages) {
    if (const auto position = mavlink_link::decode_local_position(message)) {
      ++positions;
      CHECK(position->time == Approx(118.01).margin(1e-6));
    }
  }
  CHECK(positions == 1);
}

TEST_CASE("The companion learns the health of the filter and the receiver, and the clock of the autopilot")
{
  Encoder autopilot{ mavlink_link::autopilot_endpoint };
  TelemetryReceiver receiver{ level_mount };
  const auto request = receiver.clock().request(2.0);
  Bytes bytes;
  autopilot.attitude({}, 20'000, bytes);
  autopilot.local_position({ .velocity_east = 3.0 }, 20'000, bytes);
  autopilot.filter_status({ .position_ratio = 0.4, .position_good = true }, bytes);
  autopilot.gnss_status({ .fix = GPS_FIX_TYPE_RTK_FLOAT, .position_deviation = 0.3 }, 19.9, bytes);
  autopilot.time_sync({ .answered_ns = 20'000'000'000, .asked_ns = request.asked_ns }, bytes);
  receiver.receive(bytes, 2.0);

  const auto measurement = receiver.measurement();
  CHECK(measurement.velocity.x() == Approx(3.0));
  REQUIRE(measurement.filter.has_value());
  CHECK(measurement.filter->time == Approx(20.0));
  CHECK(measurement.filter->sample.position_ratio == Approx(0.4));
  REQUIRE(measurement.gnss.has_value());
  CHECK(measurement.gnss->time == Approx(19.9));
  CHECK(measurement.gnss->sample.fix == GPS_FIX_TYPE_RTK_FLOAT);
  REQUIRE(receiver.clock().local_time(20.0).has_value());
  CHECK(*receiver.clock().local_time(20.0) == Approx(2.0).margin(1e-9));
}
