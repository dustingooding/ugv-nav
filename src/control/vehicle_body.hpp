#pragma once

namespace control {

inline constexpr double standard_gravity = 9.80665;// [m/s²]
inline constexpr double air_density = 1.225;// [kg/m³]

// Point-mass longitudinal properties. Forces are expressed per unit mass (as accelerations) to match the MPC input.
struct VehicleBody
{
  double mass{ 1500.0 };// [kg]
  double rolling_resistance{ 0.015 };// coefficient C_rr
  double drag_area{ 0.65 };// C_d·A [m²]
  double traction_coefficient{ 0.9 };// tyre/track-ground friction μ: caps drive and brake force
  double max_drive_power{ 60'000.0 };// [W]

  auto operator==(const VehicleBody&) const -> bool = default;
};

// Deceleration from gravity along the slope, rolling resistance and aerodynamic drag, for forward speed `speed` on a
// surface with rise-over-run `slope` along the direction of travel. Positive values slow the vehicle.
auto road_load(const VehicleBody& body, double speed, double slope) -> double;

struct DriveLimits
{
  double max_drive{};// largest forward drive acceleration the ground and powertrain can deliver
  double max_brake{};// largest braking deceleration the ground can take
};

// Largest drive acceleration the powertrain's power allows at `speed`: P / (m·v).
auto power_limited_drive(const VehicleBody& body, double speed) -> double;

// Traction (μ·g·cos θ) bounds both; power (P / (m·v)) further bounds drive.
auto drive_limits(const VehicleBody& body, double speed, double slope) -> DriveLimits;

}// namespace control
