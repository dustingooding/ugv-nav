#pragma once

#include <string>

#include <Eigen/Dense>

#include "control/terrain.hpp"
#include "sim/elastic_tire.hpp"
#include "sim/mujoco_world.hpp"

namespace sim {

struct MujocoTireParams
{
  ElasticTireParams grip{};
  double radius{ 0.107 };// [m] without load
  double width{ 0.12 };// [m]
  double stiffness{ 6'000.0 };// [N/m] of the tire against the load
  double damping{ 30.0 };// [N·s/m] of the tire against the load
};

// The ground under a world: the terrain of the map, and the origin of the world in the map frame.
struct GroundUnderWorld
{
  const control::Terrain& terrain;
  Eigen::Vector3d origin{ Eigen::Vector3d::Zero() };
};

// The tire of one wheel in a MujocoWorld. It gives all the force of the ground on the wheel. MuJoCo has no contact
// between them.
// - The tire touches the terrain itself, not a grid of samples: on the triangles of a height field, a wheel loses speed
//   at each edge, more with smaller triangles.
// - It is an ellipsoid about the axle, and a spring with a damper against the load. It touches the ground at one point.
// - ElasticTire gives the force in the plane of the ground.
// - The wheel turns about the y axis of its body, which points left. The body has its origin on that axis.
class MujocoTire
{
public:
  // Throws std::invalid_argument when the world has no body `wheel`.
  MujocoTire(const MujocoWorld& world, const std::string& wheel, const MujocoTireParams& params);

  // Applies the force of the ground to the wheel. Call it in MujocoWorld::step.
  void apply(MujocoWorld& world, const GroundUnderWorld& ground, double traction_coefficient);
  // Starts again with no deflection along the ground.
  void reset();

  [[nodiscard]] auto load() const -> double { return load_; }// [N]
  // [m] from the axle to the ground, at the last contact.
  [[nodiscard]] auto rolling_radius() const -> double { return rolling_radius_; }
  [[nodiscard]] auto slides() const -> bool { return tire_.slides(); }
  [[nodiscard]] auto force() const -> const TireForce& { return force_; }// [N]
  [[nodiscard]] auto motion() const -> const ContactMotion& { return motion_; }

private:
  MujocoTireParams params_;
  int body_{};
  ElasticTire tire_;
  double load_{};
  double rolling_radius_{};
  TireForce force_{};
  ContactMotion motion_{};
};

}// namespace sim
