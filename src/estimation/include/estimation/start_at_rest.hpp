#pragma once

#include <Eigen/Core>

#include "control/gnss_reading.hpp"
#include "estimation/navigation_filter.hpp"
#include "estimation/vehicle_readings.hpp"

namespace estimation {

// The start of the filter for a vehicle at rest. `specific_force` [m/s²]: the mean reading of the accelerometer, in the
// axes of the unit. It shows the tilt, the compass the heading, and the fix the position.
//
// The standard deviations are much larger than the errors of these readings. Give the filter the same fix and compass
// reading next, and standstill readings: they make it as certain as they are, and it then knows that the error of the
// position goes with that of the fix, the heading with the bias of the compass, and the tilt with the bias of the
// accelerometer.
auto start_at_rest(const NavigationFilterParams& params,
  const Eigen::Vector3d& specific_force,
  const control::GnssReading& fix,
  const CompassReading& compass) -> NavigationStart;

}// namespace estimation
