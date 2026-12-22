#include "sim/sensor_errors.hpp"

namespace sim {

ErrorProcess::ErrorProcess(const ErrorModel& model, std::uint32_t seed) : model_{ model }, random_{ seed }
{
  if (model_.scale > 0.0) { scale_factor_ = 1.0 + model_.scale * normal(); }
  if (model_.bias > 0.0) { bias_ = model_.bias * normal(); }
  if (model_.markov_deviation > 0.0) { markov_ = model_.markov_deviation * normal(); }
}

auto ErrorProcess::read(double truth, double dt) -> double
{
  if (model_.random_walk > 0.0 and dt > 0.0) { walk_ += model_.random_walk * std::sqrt(dt) * normal(); }
  if (model_.markov_deviation > 0.0 and model_.markov_time > 0.0 and dt > 0.0) {
    const double decay = std::exp(-dt / model_.markov_time);
    markov_ = decay * markov_ + model_.markov_deviation * std::sqrt(1.0 - decay * decay) * normal();
  }
  double reading = scale_factor_ * truth + bias_ + walk_ + markov_;
  if (model_.white > 0.0) { reading += model_.white * normal(); }
  if (model_.resolution > 0.0) { reading = model_.resolution * std::round(reading / model_.resolution); }
  return reading;
}

auto SourceClock::stamp(double time) const -> double
{
  const double local = model_.offset + time * (1.0 + 1e-6 * model_.rate_error_ppm);
  if (model_.resolution <= 0.0) { return local; }
  constexpr double tolerance{ 1e-9 };
  return model_.resolution * std::floor(local / model_.resolution + tolerance);
}

}// namespace sim
