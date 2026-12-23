#pragma once

#include <cstddef>
#include <variant>

#include "control/gnss_reading.hpp"
#include "control/raw_imu.hpp"
#include "estimation/navigation_filter.hpp"
#include "estimation/ring_buffer.hpp"
#include "estimation/vehicle_readings.hpp"

namespace estimation {

struct ReplayParams
{
  double span{ 0.5 };// [s] how much older than the newest IMU reading a reading can be
  std::size_t most_readings{ 512 };// the most readings to keep, which bounds the replay
};

// Uses each reading at its own time, whatever the order of arrival. It keeps the recent readings and the filter after
// each of them. A late reading goes in at its time, and the filter does the later readings again. The result is the
// same as if every reading had come in time.
//
// The stamp of each reading is on the local clock (see ClockMapping).
class ReplayingFilter
{
public:
  ReplayingFilter(const NavigationFilterParams& filter, const NavigationStart& start, const ReplayParams& params = {});

  // A reading that corrects the filter: a fix, a compass reading, a wheel speed, or what the vehicle is known to do.
  using Correction = std::variant<control::GnssReading, CompassReading, RollingStraight, Standstill, WheelSpeed>;

  void add(const control::RawImuReading& reading);

  // A correction that is newer than the newest IMU reading waits until the IMU comes to its time.
  void add(const Correction& correction);

  // The filter at the time of the newest IMU reading.
  [[nodiscard]] auto filter() const -> const NavigationFilter&;

  // How many readings came too late to use.
  [[nodiscard]] auto dropped() const -> int { return dropped_; }

private:
  using Reading = std::variant<control::RawImuReading, Correction>;
  struct Entry
  {
    Reading reading;
    NavigationFilter after;// the filter after the reading
  };

  void insert(const Reading& reading);
  void replay_from(std::size_t index);
  void use_waiting();
  void forget_old();
  [[nodiscard]] auto filter_before(std::size_t index) const -> const NavigationFilter&;

  ReplayParams params_;
  NavigationFilter oldest_;// the filter before the first entry
  RingBuffer<Entry> entries_;// in the order of their times
  RingBuffer<Correction> waiting_;// in the order of their arrival
  double newest_imu_time_{};
  int dropped_{};
};

}// namespace estimation
