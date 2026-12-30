#pragma once

#include "control/command_gate.hpp"

// The command gate again, in C++. The tests compare the proven step in Ada with it. It is not a part of the vehicle.
[[nodiscard]] auto reference_gate_step(const control::GateState& last,
  const control::GateInput& input,
  const control::CommandGateLimits& limits) -> control::GateState;
