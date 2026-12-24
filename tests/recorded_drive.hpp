#pragma once

#include <string>
#include <variant>
#include <vector>

#include "app/configuration.hpp"
#include "control/chassis.hpp"
#include "sim/body_motion.hpp"
#include "sim/ground_truth_slope.hpp"
#include "sim/surface_contact.hpp"

// Drives of the closed loop on perfect sensors, recorded once. The sensors of any sensor set then read the same drive.
namespace recorded {

struct Moment
{
  sim::BodyMotion motion;
  control::VehicleState state;// with the heading that the nose of the body points to (see sim::BodyMotion::heading)
  sim::TrueSlope ground;// under the vehicle
  double lateral_velocity{};// [m/s] of base_link, positive to the left
  double wheel_speed{};// [m/s]
  double drive_fraction{};// of the motor over the full drive: the brakes hold a vehicle at rest
  bool sliding{};// the slide flag of the controller
};

struct Drive
{
  std::vector<Moment> moments;// one each physics step
  Eigen::Isometry3d imu_mount{ Eigen::Isometry3d::Identity() };
  Eigen::Isometry3d antenna{ Eigen::Isometry3d::Identity() };
  control::SuspensionResponse suspension{};
  double side_slip{ 0.1 };// [m/s per m/s²]
};

struct DriveRequest
{
  std::string vehicle;
  std::string scenario;
  std::string terrain{ "flat" };
  std::string surface{ "dry" };
  double duration{ 60.0 };// [s]
};

inline constexpr double rest_time{ 3.0 };// [s] that the vehicle stands in Park before it drives

inline auto record(const DriveRequest& request) -> Drive
{
  auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  settings.vehicle = request.vehicle;
  settings.terrain = request.terrain;
  settings.surface = request.surface;
  const auto& scenario = *app::find_scenario(settings.scenarios, request.scenario);
  auto any = app::make_simulation(settings, {});
  Drive drive;
  std::visit(
    [&](auto& simulation) {
      auto& vehicle = app::vehicle_of(simulation);
      drive.imu_mount = simulation.config().imu_mount;
      drive.antenna = simulation.config().gnss_antenna;
      drive.suspension = simulation.config().suspension;
      drive.side_slip = simulation.config().side_slip;
      simulation.reset(app::start_pose(scenario));
      simulation.follow_waypoints(scenario.waypoints, scenario.closure);
      simulation.set_gear(control::Gear::park);
      sim::BodyAttitude suspension{ simulation.config().suspension };
      sim::BodyMotionTracker tracker;
      while (simulation.time() < request.duration) {
        if (simulation.time() >= rest_time) { simulation.set_gear(control::Gear::drive); }
        const Eigen::Vector3d force = drive.imu_mount.linear() * vehicle.imu().acceleration;
        const auto tilt = suspension.update(force.x(), force.y(), simulation.physics_dt());
        const auto state = vehicle.state();
        const auto& terrain = vehicle.terrain();
        drive.moments.push_back({ .motion = tracker.update(state,
                                    vehicle.lateral_slip(),
                                    sim::contact_frame(terrain, state.x, state.y, state.yaw),
                                    terrain.height(state.x, state.y),
                                    tilt,
                                    simulation.time()),
          .state = state,
          .ground = sim::ground_truth_slope(terrain, state),
          .lateral_velocity = vehicle.lateral_slip(),
          .wheel_speed = vehicle.wheel_speed(),
          .drive_fraction =
            state.speed > 0.0 ? vehicle.applied_drive() / simulation.config().full_drive : 0.0,
          .sliding = simulation.ground().sliding });
        auto& moment = drive.moments.back();
        moment.state.yaw = moment.motion.heading();
        simulation.step();
        (void)simulation.take_ground_readings();
      }
    },
    any);
  return drive;
}

}// namespace recorded
