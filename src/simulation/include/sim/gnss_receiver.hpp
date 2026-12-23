#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include "control/chassis.hpp"
#include "control/gnss_reading.hpp"
#include "control/sensor_spec.hpp"
#include "control/vehicle_state.hpp"
#include "sim/body_motion.hpp"
#include "sim/sensor_errors.hpp"

namespace sim {

enum class GnssFaultKind { jump, outage, fix };

// A scripted fault of the receiver from true time `start` to `end` [s]: the fixes move by `jump` [m] (east, north), no
// fix comes, or the fixes are of kind `fix`, with its errors.
struct GnssFault
{
  GnssFaultKind kind{ GnssFaultKind::outage };
  Eigen::Vector2d jump{ Eigen::Vector2d::Zero() };
  control::GnssFix fix{ control::GnssFix::code_only };
  double start{};
  double end{ std::numeric_limits<double>::infinity() };
};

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

  // The true motion of the body, each physics step. The fixes have a vertical part, with 1.5 times the errors of the
  // horizontal part.
  void update(const BodyMotion& motion);

  // The fixes that arrived by `time`, in the order of their arrival.
  [[nodiscard]] auto arrived(double time) -> std::vector<control::GnssReading>;
  // The same, each with the time of its arrival: an interface that dates each reading when it comes in.
  [[nodiscard]] auto arrivals(double time) -> std::vector<StreamSample<control::GnssReading>>;

  // Applies `fault` from its start to its end. Faults that overlap apply together.
  void add_fault(const GnssFault& fault) { faults_.push_back(fault); }

  // Starts the errors, the clock and the stream again, as at construction, with no faults.
  void reset();

private:
  // The error processes of one kind of fix: east and north position, east and north velocity, then the height and the
  // velocity up.
  struct FixProcesses
  {
    std::array<ErrorProcess, 6> channels;
  };

  [[nodiscard]] auto processes(control::GnssFix fix) -> FixProcesses&;
  [[nodiscard]] auto errors(control::GnssFix fix) const -> const control::GnssFixErrors&;
  void start();
  // Sends a fix of the true position and velocity of the antenna, with the errors and the faults of its time.
  void sample(const Eigen::Vector3d& position, const Eigen::Vector3d& velocity, bool with_vertical, double time);

  control::GnssSpec spec_;
  Eigen::Vector3d antenna_;
  std::uint32_t seed_;
  SourceClock clock_;
  std::optional<SampleStream<control::GnssReading>> stream_;
  std::vector<FixProcesses> processes_;
  std::optional<double> last_yaw_;
  double last_time_{};
  std::optional<double> last_sample_time_;
  std::vector<GnssFault> faults_;
};

}// namespace sim
