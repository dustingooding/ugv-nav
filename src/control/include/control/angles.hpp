#pragma once

#include <cmath>
#include <numbers>

namespace control {

inline auto wrap_angle(double angle) -> double
{
  return std::remainder(angle, 2.0 * std::numbers::pi);
}

inline auto unwrap_near(double angle, double reference) -> double
{
  return reference + wrap_angle(angle - reference);
}

}// namespace control
