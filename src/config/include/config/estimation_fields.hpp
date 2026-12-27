#pragma once

#include "config/fields.hpp"
#include "control/estimate_switch.hpp"
#include "estimation/navigation_filter.hpp"

// The fields of the parameter structures of the state estimator, in SI units. A program that includes this file links the
// estimation library.
namespace config {

template<typename Visitor> void describe(Visitor& visitor, estimation::PositionGateParams& gate)
{
  visitor.field("most_deviations", gate.most_deviations);
  visitor.field("settle_time", gate.settle_time);
  visitor.field("short_settle_time", gate.short_settle_time);
}

template<typename Visitor> void describe(Visitor& visitor, estimation::NavigationFilterTuning& tuning)
{
  visitor.field("position_gate", tuning.position_gate);
  visitor.field("wheel_gate_deviations", tuning.wheel_gate_deviations);
  visitor.field("least_noise_fraction", tuning.least_noise_fraction);
  visitor.field("maneuver_time", tuning.maneuver_time);
}

template<typename Visitor> void describe(Visitor& visitor, control::EstimateSwitchParams& backup)
{
  visitor.field("silence", backup.silence);
  visitor.field("rest_speed", backup.rest_speed);
}

}// namespace config
