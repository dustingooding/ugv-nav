#pragma once

#include <bit>
#include <cstdint>

namespace assured {

namespace c_interface {
extern "C" auto assured_bounded_value(std::uint64_t value_bits, std::uint64_t lower_bits, std::uint64_t upper_bits) noexcept
  -> double;
}// namespace c_interface

// Gives the value within [lower, upper]. The result is always finite. It is zero when the value is not finite, or when the
// limits are not usable: usable limits are finite, and zero is between them.
// The contract in assured-bounded_value.ads states this, and GNATprove proves it for all inputs.
inline auto bounded_value(double value, double lower, double upper) noexcept -> double
{
  return c_interface::assured_bounded_value(
    std::bit_cast<std::uint64_t>(value), std::bit_cast<std::uint64_t>(lower), std::bit_cast<std::uint64_t>(upper));
}

}// namespace assured
