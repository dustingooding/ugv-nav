#include "sim/mujoco_tire.hpp"

#include <span>
#include <stdexcept>

namespace sim {

namespace {
  using ConstVector = Eigen::Map<const Eigen::Vector3d>;

  auto contacts(const MujocoWorld& world) -> std::span<const mjContact>
  {
    return { world.state().contact, static_cast<std::size_t>(world.state().ncon) };
  }

  auto touches(const mjContact& contact, int geom) -> bool
  {
    return contact.geom[0] == geom or contact.geom[1] == geom;
  }

  // The mean point on the ground and the upward normal of the contacts of a wheel.
  struct WheelContact
  {
    Eigen::Vector3d point{ Eigen::Vector3d::Zero() };
    Eigen::Vector3d normal{ Eigen::Vector3d::Zero() };
    int count{};
  };

  auto wheel_contact(const MujocoWorld& world, int geom) -> WheelContact
  {
    WheelContact found;
    for (const auto& contact : contacts(world)) {
      if (not touches(contact, geom)) { continue; }
      // The normal of MuJoCo points from the first geom to the second.
      const double toward_wheel = contact.geom[1] == geom ? 1.0 : -1.0;
      const Eigen::Vector3d normal = toward_wheel * ConstVector{ contact.frame };
      // The contact of MuJoCo is halfway between the ground and the deepest point of the wheel in it.
      found.point += ConstVector{ contact.pos } - 0.5 * contact.dist * normal;
      found.normal += normal;
      ++found.count;
    }
    if (found.count > 0) {
      found.point /= found.count;
      found.normal.normalize();
    }
    return found;
  }
}// namespace

MujocoTire::MujocoTire(const MujocoWorld& world, const std::string& wheel, const ElasticTireParams& params)
  : geom_{ mj_name2id(&world.model(), mjOBJ_GEOM, wheel.c_str()) }, tire_{ params }
{
  if (geom_ < 0) { throw std::invalid_argument{ "the MuJoCo model has no geom \"" + wheel + "\"" }; }
  body_ = world.model().geom_bodyid[geom_];
}

void MujocoTire::apply(MujocoWorld& world, double traction_coefficient)
{
  auto& state = world.state();
  const auto contact = wheel_contact(world, geom_);
  if (contact.count == 0) {
    tire_.reset();
    force_ = {};
    motion_ = {};
    return;
  }
  // The heading of the wheel lies in the ground, across its axle.
  const auto turn = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>{ state.xmat + 9 * body_ };
  const Eigen::Vector3d axle = turn.col(1);
  const Eigen::Vector3d forward = axle.cross(contact.normal).normalized();
  const Eigen::Vector3d left = contact.normal.cross(forward);

  Eigen::Matrix<double, 6, 1> velocity;// the angular part, then the velocity of the wheel center, in the axes of the map
  mj_objectVelocity(&world.model(), &state, mjOBJ_GEOM, geom_, velocity.data(), 0);
  const Eigen::Vector3d center_velocity = velocity.tail<3>();
  const Eigen::Vector3d arm = contact.point - ConstVector{ state.geom_xpos + 3 * geom_ };
  const Eigen::Vector3d surface_velocity = center_velocity + velocity.head<3>().cross(arm);
  motion_ = { .ground_speed = center_velocity.dot(forward),
    .slip_speed = -surface_velocity.dot(forward),
    .lateral_speed = surface_velocity.dot(left) };

  force_ = tire_.update(motion_, load_, traction_coefficient, world.model().opt.timestep);
  const Eigen::Vector3d force = force_.drive * forward + force_.lateral * left;
  const Eigen::Vector3d no_torque = Eigen::Vector3d::Zero();
  mj_applyFT(&world.model(), &state, force.data(), no_torque.data(), contact.point.data(), body_, state.qfrc_applied);
}

void MujocoTire::read_load(const MujocoWorld& world)
{
  load_ = 0.0;
  for (int i = 0; i < world.state().ncon; ++i) {
    if (not touches(world.state().contact[i], geom_)) { continue; }
    Eigen::Matrix<double, 6, 1> force;
    mj_contactForce(&world.model(), &world.state(), i, force.data());
    load_ += force[0];
  }
}

}// namespace sim
