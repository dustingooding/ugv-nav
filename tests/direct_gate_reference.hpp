#pragma once

#include "control/direct_gate.hpp"

// The direct gate again, in C++. The tests compare the proven step in Ada with it. It is not a part of the vehicle.
[[nodiscard]] auto reference_direct_gate_step(const control::DirectGateState& last,
  const control::DirectGateInput& input,
  const control::DirectGateLimits& limits) -> control::DirectGateState;
