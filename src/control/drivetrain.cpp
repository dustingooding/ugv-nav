#include "control/drivetrain.hpp"

#include <algorithm>
#include <cmath>

namespace control {

namespace {
  // Both axles turn at the same speed. At a light drive both tires slip by the same ratio, so each axle passes a force
  // in proportion to its load. An axle that reaches its grip passes no more, and the other axle takes the rest. Past the
  // grip of both axles, they share the excess by load and both spin.
  auto locked_split(double drive, const AxleContacts& axles) -> AxlePair
  {
    const double total_load = axles.front.load + axles.rear.load;
    const double front_share = total_load > 0.0 ? axles.front.load / total_load : 0.5;
    const double total_grip = axles.front.grip + axles.rear.grip;
    if (drive >= total_grip) {
      const double excess = drive - total_grip;
      return { .front = axles.front.grip + excess * front_share, .rear = axles.rear.grip + excess * (1.0 - front_share) };
    }
    const AxlePair by_load{ .front = drive * front_share, .rear = drive * (1.0 - front_share) };
    if (by_load.front > axles.front.grip) { return { .front = axles.front.grip, .rear = drive - axles.front.grip }; }
    if (by_load.rear > axles.rear.grip) { return { .front = drive - axles.rear.grip, .rear = axles.rear.grip }; }
    return by_load;
  }

  // The axles share the drive equally while the half fits the grip of the weaker axle. Past that, the weaker axle
  // passes its grip and the stronger axle takes the rest, up to the torque bias ratio times the weaker axle's torque.
  auto limited_slip_split(double drive, double torque_bias_ratio, const AxleContacts& axles) -> AxlePair
  {
    const double half = 0.5 * drive;
    const double weaker_grip = std::min(axles.front.grip, axles.rear.grip);
    if (half <= weaker_grip) { return { .front = half, .rear = half }; }
    const double weaker = std::max(weaker_grip, drive / (1.0 + torque_bias_ratio));
    const double stronger = drive - weaker;
    return axles.front.grip <= axles.rear.grip ? AxlePair{ .front = weaker, .rear = stronger }
                                               : AxlePair{ .front = stronger, .rear = weaker };
  }

  auto center_split(const Drivetrain& drivetrain, double drive, const AxleContacts& axles) -> AxlePair
  {
    switch (drivetrain.center_differential) {
    case Differential::open:
      return { .front = 0.5 * drive, .rear = 0.5 * drive };
    case Differential::limited_slip:
      return limited_slip_split(drive, drivetrain.torque_bias_ratio, axles);
    case Differential::locked:
      return locked_split(drive, axles);
    }
    return {};
  }
}// namespace

auto split_drive(const Drivetrain& drivetrain, double drive, const AxleContacts& axles) -> AxlePair
{
  switch (drivetrain.driven_axles) {
  case DrivenAxles::front:
    return { .front = drive, .rear = 0.0 };
  case DrivenAxles::rear:
    return { .front = 0.0, .rear = drive };
  case DrivenAxles::all: {
    // Drive braking shares the torque the same way as the drive.
    const auto split = center_split(drivetrain, std::abs(drive), axles);
    return { .front = std::copysign(split.front, drive), .rear = std::copysign(split.rear, drive) };
  }
  }
  return {};
}

}// namespace control
