#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include "control/chassis.hpp"
#include "control/gnss_reading.hpp"
#include "control/sensor_spec.hpp"
#include "control/vehicle_state.hpp"
#include "sim/sensor_errors.hpp"

namespace sim {

// A GNSS receiver with its antenna at a mount of the vehicle. Each fix is the true position and velocity of the antenna
// with the errors of the kind of fix, stamped on the receiver's clock. It arrives through the timing of the receiver.
// The position and the velocity are in the map frame, as the boundary translation from latitude and longitude gives
// them.
class GnssReceiver
{
public:
  GnssReceiver(const control::GnssSpec& spec, const Eigen::Isometry3d& antenna, std::uint32_t seed);

  // The true pose and speed of base_link and its lateral velocity [m/s] (positive left) at true time `time`, each
  // physics step. The velocity of the antenna adds the turn over its lever arm, with the yaw rate from the change of
  // heading since the last call.
  void update(const control::VehicleState& truth, double lateral_velocity, double time);

  // The fixes that arrived by `time`, in the order of their arrival.
  [[nodiscard]] auto arrived(double time) -> std::vector<control::GnssReading>;

  // Starts the errors, the clock and the stream again, as at construction.
  void reset();

private:
  // The error processes of one kind of fix: east and north position, east and north velocity.
  struct FixProcesses
  {
    std::array<ErrorProcess, 4> channels;
  };

  [[nodiscard]] auto processes(control::GnssFix fix) -> FixProcesses&;
  [[nodiscard]] auto errors(control::GnssFix fix) const -> const control::GnssFixErrors&;
  void start();

  control::GnssSpec spec_;
  Eigen::Vector2d antenna_;
  std::uint32_t seed_;
  SourceClock clock_;
  std::optional<SampleStream<control::GnssReading>> stream_;
  std::vector<FixProcesses> processes_;
  std::optional<double> last_yaw_;
  double last_time_{};
  std::optional<double> last_sample_time_;
};

}// namespace sim
