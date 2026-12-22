#include "sim/body_attitude.hpp"

#include <numbers>

namespace sim {

namespace {
  // One step of a second-order response toward `target`, with the rate updated first (semi-implicit Euler).
  void respond(double& angle, double& rate, double target, double frequency, double damping, double dt)
  {
    if (frequency <= 0.0) {
      angle = target;
      rate = 0.0;
      return;
    }
    const double natural = 2.0 * std::numbers::pi * frequency;
    rate += (natural * natural * (target - angle) - 2.0 * damping * natural * rate) * dt;
    angle += rate * dt;
  }
}// namespace

auto BodyAttitude::update(double longitudinal_acceleration, double lateral_acceleration, double dt) -> BodyTilt
{
  respond(tilt_.pitch,
    tilt_.pitch_rate,
    -response_.pitch_gradient * longitudinal_acceleration,
    response_.frequency,
    response_.damping,
    dt);
  respond(tilt_.roll,
    tilt_.roll_rate,
    response_.roll_gradient * lateral_acceleration,
    response_.frequency,
    response_.damping,
    dt);
  return tilt_;
}

}// namespace sim
