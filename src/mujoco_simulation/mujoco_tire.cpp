#include "sim/mujoco_tire.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sim {

namespace {
  struct Contact
  {
    Eigen::Vector3d point;// of the wheel, the deepest in the ground, in the map frame
    Eigen::Vector3d normal;// of the ground there
    double depth{};// [m] negative in the air
  };

  auto ground_normal(const control::Terrain& terrain, const Eigen::Vector3d& at) -> Eigen::Vector3d
  {
    const auto slope = terrain.gradient(at.x(), at.y());
    return Eigen::Vector3d{ -slope.east, -slope.north, 1.0 }.normalized();
  }

  // The point of the ellipsoid about `axle` that is the farthest against `normal`.
  auto lowest_point(const Eigen::Vector3d& center,
    const Eigen::Vector3d& axle,
    const Eigen::Vector3d& normal,
    const MujocoTireParams& wheel) -> Eigen::Vector3d
  {
    const Eigen::Vector3d along_axle = normal.dot(axle) * axle;
    const Eigen::Vector3d across_axle = normal - along_axle;
    const double half_width = 0.5 * wheel.width;
    const Eigen::Vector3d scaled =
      wheel.radius * wheel.radius * across_axle + half_width * half_width * along_axle;
    return center - scaled / std::sqrt(scaled.dot(normal));
  }

  auto find_contact(const control::Terrain& terrain,
    const Eigen::Vector3d& center,
    const Eigen::Vector3d& axle,
    const MujocoTireParams& wheel) -> Contact
  {
    // The ground at the contact gives the contact. On ground that is much flatter than the wheel, two rounds are enough.
    constexpr int rounds = 2;
    Contact contact{ .point = center, .normal = ground_normal(terrain, center) };
    for (int i = 0; i < rounds; ++i) {
      contact.point = lowest_point(center, axle, contact.normal, wheel);
      contact.normal = ground_normal(terrain, contact.point);
    }
    const double below = terrain.height(contact.point.x(), contact.point.y()) - contact.point.z();
    contact.depth = below * contact.normal.z();
    return contact;
  }
}// namespace

MujocoTire::MujocoTire(const MujocoWorld& world, const std::string& wheel, const MujocoTireParams& params)
  : params_{ params }, body_{ mj_name2id(&world.model(), mjOBJ_BODY, wheel.c_str()) }, tire_{ params.grip },
    rolling_radius_{ params.radius }
{
  if (body_ < 0) { throw std::invalid_argument{ "the MuJoCo model has no body \"" + wheel + "\"" }; }
}

void MujocoTire::reset()
{
  tire_.reset();
  force_ = {};
  motion_ = {};
}

void MujocoTire::apply(MujocoWorld& world, const GroundUnderWorld& ground, double traction_coefficient)
{
  auto& state = world.state();
  const auto turn = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>{ state.xmat + 9 * body_ };
  const Eigen::Vector3d axle = turn.col(1);
  const Eigen::Vector3d center = Eigen::Map<const Eigen::Vector3d>{ state.xpos + 3 * body_ } + ground.origin;
  const auto contact = find_contact(ground.terrain, center, axle, params_);

  // The angular part, then the velocity of the wheel center, in the axes of the map.
  Eigen::Matrix<double, 6, 1> velocity;
  mj_objectVelocity(&world.model(), &state, mjOBJ_XBODY, body_, velocity.data(), 0);
  const Eigen::Vector3d center_velocity = velocity.tail<3>();
  // The tread touches the ground, which is above the lowest point of the round wheel by the depth.
  const Eigen::Vector3d on_ground = contact.point + contact.depth * contact.normal;
  const Eigen::Vector3d surface_velocity = center_velocity + velocity.head<3>().cross(on_ground - center);

  load_ = contact.depth > 0.0
            ? std::max(0.0, params_.stiffness * contact.depth - params_.damping * surface_velocity.dot(contact.normal))
            : 0.0;
  if (load_ == 0.0) {
    reset();
    return;
  }
  // The heading of the wheel lies in the ground, across its axle.
  const Eigen::Vector3d forward = axle.cross(contact.normal).normalized();
  const Eigen::Vector3d left = contact.normal.cross(forward);
  rolling_radius_ = (center - on_ground).dot(contact.normal);
  motion_ = { .ground_speed = center_velocity.dot(forward),
    .slip_speed = -surface_velocity.dot(forward),
    .lateral_speed = surface_velocity.dot(left) };
  force_ = tire_.update(motion_, load_, traction_coefficient, world.model().opt.timestep);

  const Eigen::Vector3d force = load_ * contact.normal + force_.drive * forward + force_.lateral * left;
  const Eigen::Vector3d no_torque = Eigen::Vector3d::Zero();
  const Eigen::Vector3d point = on_ground - ground.origin;
  mj_applyFT(&world.model(), &state, force.data(), no_torque.data(), point.data(), body_, state.qfrc_applied);
}

}// namespace sim
