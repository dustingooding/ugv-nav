#pragma once

namespace control {

enum class DrivenAxles { front, rear, all };

// A differential. The center differential shares the torque between the front and rear axles of an all-wheel drive.
// - open: each axle gets half of the torque. The axle with less grip sets the limit, and its wheels spin.
// - limited_slip: the axle with more grip gets at most `torque_bias_ratio` times the torque of the other axle.
// - locked: both axles turn at the same speed. The torque goes to the axle that grips.
enum class Differential { open, limited_slip, locked };

struct Drivetrain
{
  DrivenAxles driven_axles{ DrivenAxles::all };
  Differential center_differential{ Differential::locked };
  double torque_bias_ratio{ 3.0 };

  auto operator==(const Drivetrain&) const -> bool = default;
};

// A value for each axle. Forces are per unit mass of the vehicle.
struct AxlePair
{
  double front{};
  double rear{};

  auto operator==(const AxlePair&) const -> bool = default;
};

// The normal load on an axle and the largest force that its tires pass (μ times the load). Both are per unit mass of
// the vehicle.
struct AxleContact
{
  double load{};
  double grip{};
};

struct AxleContacts
{
  AxleContact front{};
  AxleContact rear{};
};

// The drive (or the drive braking) that the drivetrain applies to each axle, as a tire force per unit mass. An axle
// that gets more than its grip spins its wheels (or locks them when the drive brakes).
auto split_drive(const Drivetrain& drivetrain, double drive, const AxleContacts& axles) -> AxlePair;

}// namespace control
