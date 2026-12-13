#include "sim/mavlink_guided_link.hpp"

#include <ctime>

namespace sim {

namespace {
  auto thread_cpu_ms() -> double
  {
    timespec now{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &now);
    return static_cast<double>(now.tv_sec) * 1e3 + static_cast<double>(now.tv_nsec) * 1e-6;
  }
}// namespace

MavlinkGuidedLink::MavlinkGuidedLink(MavlinkLinkParams params)
  : params_{ params }, telemetry_{ params.rates, params.imu_mount },
    receiver_{ params.imu_mount, params.yaw_acceleration_time_constant }
{}

void MavlinkGuidedLink::publish(double time, const AutopilotSample& sample)
{
  telemetry_.publish(time, sample, to_companion_);
}

auto MavlinkGuidedLink::receive() -> mavlink_link::CompanionMeasurement
{
  const double start = thread_cpu_ms();
  receiver_.receive(to_companion_);
  to_companion_.clear();
  auto measurement = receiver_.measurement();
  companion_cpu_ms_ = thread_cpu_ms() - start;
  return measurement;
}

auto MavlinkGuidedLink::transmit(const control::GuidedCommand& command, double time) -> mavlink_link::Bytes
{
  const double start = thread_cpu_ms();
  mavlink_link::Bytes frame;
  companion_.guided_setpoint(command, mavlink_link::boot_time_ms(time), frame);
  companion_cpu_ms_ += thread_cpu_ms() - start;
  return frame;
}

auto MavlinkGuidedLink::deliver(const mavlink_link::Bytes& frame) -> std::optional<control::GuidedCommand>
{
  messages_.clear();
  autopilot_parser_.push(frame, messages_);
  std::optional<control::GuidedCommand> command;
  for (const auto& message : messages_) {
    if (auto setpoint = mavlink_link::decode_guided_setpoint(message)) { command = setpoint; }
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
  companion_cpu_ms_ = 0.0;
}

}// namespace sim
