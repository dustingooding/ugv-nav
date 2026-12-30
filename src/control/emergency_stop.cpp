#include "control/emergency_stop.hpp"

namespace control {

void EmergencyStopLatch::engage(EmergencyStopCause cause)
{
  state_ = assured::engage_stop(state_, static_cast<std::uint64_t>(cause));
}

void EmergencyStopLatch::release() { state_ = assured::release_stop(state_); }

void EmergencyStopLatch::request(Gear gear)
{
  state_ = assured::request_gear(state_, static_cast<std::uint64_t>(gear));
}

void EmergencyStopLatch::report_solve(double measured_at, bool usable, double failure_time)
{
  state_ = assured::report_solve(state_, measured_at, usable, failure_time);
}

auto EmergencyStopLatch::gear() const -> Gear
{
  return state_.gear == static_cast<std::uint64_t>(Gear::drive) ? Gear::drive : Gear::park;
}

auto EmergencyStopLatch::is_latched() const -> bool { return state_.latched != 0; }

auto EmergencyStopLatch::cause() const -> std::optional<EmergencyStopCause>
{
  if (not is_latched()) { return std::nullopt; }
  return static_cast<EmergencyStopCause>(state_.cause);
}

}// namespace control
