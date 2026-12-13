#include "app/app_settings.hpp"

#include "app/surfaces.hpp"
#include "app/terrains.hpp"

namespace app {

using control::SurfaceField;
using control::Terrain;
using control::VehicleState;

auto to_string(VehicleKind kind) -> const char* { return kind == VehicleKind::ackermann ? "ackermann" : "skid_steer"; }

auto parse_vehicle_kind(std::string_view text) -> std::optional<VehicleKind>
{
  if (text == "ackermann") { return VehicleKind::ackermann; }
  if (text == "skid_steer") { return VehicleKind::skid_steer; }
  return std::nullopt;
}

auto active_terrain(const AppSettings& settings) -> Terrain
{
  const auto preset = find_terrain(settings.terrain);
  Terrain terrain = preset ? scaled(preset->terrain, settings.terrain_scale) : Terrain{};
  terrain.samples = settings.elevation_samples;
  return terrain;
}

auto active_surface(const AppSettings& settings) -> SurfaceField
{
  const auto preset = find_surface(settings.surface);
  return preset ? grip_scaled(preset->surface, settings.surface_grip_scale) : SurfaceField{};
}

auto to_string(AckermannDrive drive) -> const char* { return drive == AckermannDrive::direct ? "direct" : "guided"; }

auto parse_ackermann_drive(std::string_view text) -> std::optional<AckermannDrive>
{
  if (text == "direct") { return AckermannDrive::direct; }
  if (text == "guided") { return AckermannDrive::guided; }
  return std::nullopt;
}

auto vehicle_label(const AppSettings& settings) -> std::string
{
  if (settings.vehicle == VehicleKind::ackermann and settings.ackermann.drive.kind == AckermannDrive::guided) {
    return "ackermann_guided";
  }
  return to_string(settings.vehicle);
}

auto make_simulation(const AppSettings& settings, const VehicleState& pose) -> AnySimulation
{
  if (settings.vehicle == VehicleKind::ackermann) {
    const auto& setup = settings.ackermann;
    AckermannPlant plant{ setup.plant, pose, active_terrain(settings), active_surface(settings) };
    AckermannController controller{ prediction_model(setup), controller_config(setup) };
    if (setup.drive.kind == AckermannDrive::guided) {
      GuidedAckermannSimulation simulation{ simulation_config(settings, setup),
        AutopilotPlant{ std::move(plant), autopilot_params(setup) },
        std::move(controller),
        GuidedDrive{ guided_drive_params(setup) } };
      install_control_hook(simulation, settings);
      return simulation;
    }
    AckermannSimulation simulation{ simulation_config(settings, setup), std::move(plant), std::move(controller) };
    install_control_hook(simulation, settings);
    return simulation;
  }
  const auto& setup = settings.skid_steer;
  SkidSteerSimulation simulation{ simulation_config(settings, setup),
    SkidSteerPlant{ setup.plant, pose, active_terrain(settings), active_surface(settings) },
    SkidSteerController{ prediction_model(setup), setup.mpc },
    TrackSpeedDrive{ setup.drive } };
  install_control_hook(simulation, settings);
  return simulation;
}

}// namespace app
