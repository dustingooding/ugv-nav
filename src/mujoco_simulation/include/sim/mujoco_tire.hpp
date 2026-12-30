#pragma once

#include <string>

#include "sim/elastic_tire.hpp"
#include "sim/mujoco_world.hpp"

namespace sim {

// The tire of one wheel in a MujocoWorld. MuJoCo gives the load of the wheel, and this tire gives the force in the
// plane of the ground.
// - The geom of the wheel has a frictionless contact (`condim` 1) with priority over the ground.
// - The wheel turns about the y axis of its body, which points left. The geom is centered on that axis.
class MujocoTire
{
public:
  // Throws std::invalid_argument when the world has no geom `wheel`.
  MujocoTire(const MujocoWorld& world, const std::string& wheel, const ElasticTireParams& params);

  // Applies the force of the tire to its wheel. Call it in MujocoWorld::step. It uses the load of the last step.
  void apply(MujocoWorld& world, double traction_coefficient);
  // Takes the load of the step that just ended.
  void read_load(const MujocoWorld& world);

  [[nodiscard]] auto load() const -> double { return load_; }// [N]
  [[nodiscard]] auto force() const -> const TireForce& { return force_; }// [N]
  [[nodiscard]] auto motion() const -> const ContactMotion& { return motion_; }

private:
  int geom_{};
  int body_{};
  ElasticTire tire_;
  double load_{};
  TireForce force_{};
  ContactMotion motion_{};
};

}// namespace sim
