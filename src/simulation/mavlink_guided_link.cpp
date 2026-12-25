#include "sim/mavlink_guided_link.hpp"

#include <utility>

#include "control/thread_cpu_time.hpp"

namespace sim {

using control::thread_cpu_ms;

MavlinkGuidedLink::MavlinkGuidedLink(MavlinkLinkParams params)
  : params_{ params }, telemetry_{ params.rates, params.imu_mount, params.autopilot_clock },
    receiver_{ params.imu_mount, params.yaw_acceleration_time_constant }
{}

void MavlinkGuidedLink::publish(double time, const AutopilotSample& sample)
{
  Arrival arrival{ .time = time };
  telemetry_.publish(time, sample, arrival.bytes);
  to_companion_.push_back(std::move(arrival));
}

auto MavlinkGuidedLink::receive() -> mavlink_link::CompanionMeasurement
{
  const double start = thread_cpu_ms();
  for (const auto& arrival : to_companion_) { receiver_.receive(arrival.bytes, arrival.time); }
  to_companion_.clear();
  auto measurement = receiver_.measurement();
  companion_cpu_ms_ = thread_cpu_ms() - start;
  return measurement;
}

auto MavlinkGuidedLink::estimate(const mavlink_link::CompanionMeasurement& measurement)
  -> std::optional<control::StateEstimate>
{
  const double start = thread_cpu_ms();
  auto estimate = estimate_adapter_.update(measurement, receiver_.clock());
  companion_cpu_ms_ += thread_cpu_ms() - start;
  return estimate;
}

auto MavlinkGuidedLink::time_request(double time) -> std::optional<mavlink_link::Bytes>
{
  if (not receiver_.clock().request_due(time)) { return std::nullopt; }
  mavlink_link::Bytes frame;
  companion_.time_sync(receiver_.clock().request(time), frame);
  return frame;
}

auto MavlinkGuidedLink::transmit(const control::GuidedCommand& command, double time) -> mavlink_link::Bytes
{
  const double start = thread_cpu_ms();
  mavlink_link::Bytes frame;
  companion_.guided_setpoint(command, mavlink_link::boot_time_ms(time), frame);
  companion_cpu_ms_ += thread_cpu_ms() - start;
  return frame;
}

auto MavlinkGuidedLink::deliver(const mavlink_link::Bytes& frame, double time)
  -> std::optional<control::GuidedCommand>
{
  messages_.clear();
  autopilot_parser_.push(frame, messages_);
  std::optional<control::GuidedCommand> command;
  for (const auto& message : messages_) {
    if (auto setpoint = mavlink_link::decode_guided_setpoint(message)) { command = setpoint; }
    if (const auto request = mavlink_link::decode_time_sync(message)) {
      Arrival answer{ .time = time };
      telemetry_.answer(*request, time, answer.bytes);
      to_companion_.push_back(std::move(answer));
    }
  }
  return command;
}

auto MavlinkGuidedLink::dropped_frames() const -> std::uint64_t
{
  return receiver_.parser().dropped() + autopilot_parser_.dropped();
}

void MavlinkGuidedLink::reset()
{
  telemetry_.reset();
  to_companion_.clear();
  receiver_.reset();
  estimate_adapter_.reset();
  companion_cpu_ms_ = 0.0;
}

}// namespace sim
