#include "app/operator_mission.hpp"

#include "app/sensor_switches.hpp"

#include <array>
#include <format>
#include <string_view>

namespace app {

namespace {
  using nlohmann::json;
  using StepResult = std::expected<MissionStep, std::string>;

  constexpr std::array step_names{
    "gear", "waypoints", "wait", "wait_s", "auto_approve", "approve", "expect_verdict", "emergency_stop", "zones",
    "gnss_fault", "sensors"
  };

  auto parse_gear(const json& value) -> StepResult
  {
    const auto name = value.is_string() ? value.get<std::string>() : std::string{};
    if (name == "park") { return GearStep{ control::Gear::park }; }
    if (name == "drive") { return GearStep{ control::Gear::drive }; }
    return std::unexpected("gear must be 'park' or 'drive'");
  }

  auto parse_route(const json& step) -> StepResult
  {
    const auto mode = step.value("mode", std::string{ "replace" });
    if (mode != "replace" and mode != "append") { return std::unexpected("mode must be 'replace' or 'append'"); }
    json body = step;
    body.erase("mode");
    body["points"] = body.at("waypoints");
    body.erase("waypoints");
    return parse_waypoint_request(body).transform([&](WaypointRequest request) -> MissionStep {
      return RouteStep{ .request = std::move(request), .mode = mode == "append" ? RouteMode::append : RouteMode::replace };
    });
  }

  auto parse_wait(const json& value) -> StepResult
  {
    const auto name = value.is_string() ? value.get<std::string>() : std::string{};
    if (name == "arrived") { return WaitStep{ MissionEvent::arrived }; }
    if (name == "parked") { return WaitStep{ MissionEvent::parked }; }
    if (name == "pending") { return WaitStep{ MissionEvent::pending }; }
    if (name == "blocked") { return WaitStep{ MissionEvent::blocked }; }
    if (name == "breach") { return WaitStep{ MissionEvent::breach }; }
    if (name == "clear") { return WaitStep{ MissionEvent::clear }; }
    return std::unexpected("wait must be 'arrived', 'parked', 'pending', 'blocked', 'breach' or 'clear'");
  }

  auto parse_seconds(const json& value) -> StepResult
  {
    if (not value.is_number() or value.get<double>() < 0.0) { return std::unexpected("wait_s must be a number of seconds, 0 or more"); }
    return WaitSecondsStep{ value.get<double>() };
  }

  auto parse_flag(const json& value, std::string_view name) -> std::expected<bool, std::string>
  {
    if (not value.is_boolean()) { return std::unexpected(std::format("{} must be true or false", name)); }
    return value.get<bool>();
  }

  auto parse_verdict(const json& value) -> StepResult
  {
    const auto name = value.is_string() ? value.get<std::string>() : std::string{};
    if (name == "traversable") { return ExpectVerdictStep{ true }; }
    if (name == "impassable") { return ExpectVerdictStep{ false }; }
    return std::unexpected("expect_verdict must be 'traversable' or 'impassable'");
  }

  auto parse_fix(const json& value) -> std::expected<control::GnssFix, std::string>
  {
    const auto name = value.is_string() ? value.get<std::string>() : std::string{};
    if (name == "code_only") { return control::GnssFix::code_only; }
    if (name == "rtk_float") { return control::GnssFix::rtk_float; }
    if (name == "rtk_fixed") { return control::GnssFix::rtk_fixed; }
    return std::unexpected("fix must be 'code_only', 'rtk_float' or 'rtk_fixed'");
  }

  auto parse_gnss_fault(const json& value) -> StepResult
  {
    if (not value.is_object()) { return std::unexpected("gnss_fault must be an object"); }
    const int named = static_cast<int>(value.contains("jump")) + static_cast<int>(value.contains("outage"))
                      + static_cast<int>(value.contains("fix"));
    if (named != 1) { return std::unexpected("gnss_fault names one of: jump, outage, fix"); }
    GnssFaultStep step;
    if (value.contains("duration_s")) {
      const auto& duration = value.at("duration_s");
      if (not duration.is_number() or duration.get<double>() < 0.0) {
        return std::unexpected("duration_s must be a number of seconds, 0 or more");
      }
      step.duration = duration.get<double>();
    }
    if (value.contains("jump")) {
      const auto& jump = value.at("jump");
      if (not jump.is_array() or jump.size() != 2 or not jump[0].is_number() or not jump[1].is_number()) {
        return std::unexpected("jump must be an east and a north offset in metres");
      }
      step.kind = sim::GnssFaultKind::jump;
      step.jump = { jump[0].get<double>(), jump[1].get<double>() };
      return step;
    }
    if (value.contains("outage")) {
      if (value.at("outage") != true) { return std::unexpected("outage must be true"); }
      step.kind = sim::GnssFaultKind::outage;
      return step;
    }
    return parse_fix(value.at("fix")).transform([&](control::GnssFix fix) -> MissionStep {
      step.kind = sim::GnssFaultKind::fix;
      step.fix = fix;
      return step;
    });
  }

  auto parse_sensors(const json& value) -> StepResult
  {
    if (not value.is_object() or value.empty()) {
      return std::unexpected("sensors must name sensors with true or false");
    }
    SensorsStep step;
    for (const auto& [name, on] : value.items()) {
      const auto sensor = parse_vehicle_sensor(name);
      if (not sensor) { return std::unexpected(std::format("unknown sensor: {}", name)); }
      if (not on.is_boolean()) { return std::unexpected(std::format("{} must be true or false", name)); }
      step.speaks[*sensor] = on.get<bool>();
    }
    return step;
  }

  // The name of the step: the one key of the object that names a step.
  auto step_name(const json& step) -> std::expected<std::string, std::string>
  {
    std::string found;
    for (const auto* name : step_names) {
      if (not step.contains(name)) { continue; }
      if (not found.empty()) { return std::unexpected(std::format("a step has both '{}' and '{}'", found, name)); }
      found = name;
    }
    if (found.empty()) {
      return std::unexpected(
        "a step names none of: gear, waypoints, wait, wait_s, auto_approve, approve, expect_verdict, emergency_stop, zones, "
        "gnss_fault, sensors");
    }
    return found;
  }

  auto parse_step(const json& step) -> StepResult
  {
    if (not step.is_object()) { return std::unexpected("a step must be an object"); }
    return step_name(step).and_then([&](const std::string& name) -> StepResult {
      const auto& value = step.at(name);
      if (name == "gear") { return parse_gear(value); }
      if (name == "waypoints") { return parse_route(step); }
      if (name == "zones") {
        return parse_zone_request(step).transform(
          [](ZoneRequest request) -> MissionStep { return ZonesStep{ .request = std::move(request) }; });
      }
      if (name == "wait") { return parse_wait(value); }
      if (name == "wait_s") { return parse_seconds(value); }
      if (name == "auto_approve") {
        return parse_flag(value, name).transform([](bool on) -> MissionStep { return AutoApproveStep{ on }; });
      }
      if (name == "approve") {
        return parse_flag(value, name).transform([](bool on) -> MissionStep { return ApproveStep{ on }; });
      }
      if (name == "emergency_stop") {
        return parse_flag(value, name).transform([](bool on) -> MissionStep { return EmergencyStopStep{ on }; });
      }
      if (name == "gnss_fault") { return parse_gnss_fault(value); }
      if (name == "sensors") { return parse_sensors(value); }
      return parse_verdict(value);
    });
  }

  auto point_count(const WaypointRequest& request) -> std::size_t
  {
    return request.frame == WaypointFrame::map ? request.map_points.size() : request.geodetic_points.size();
  }
}// namespace

auto parse_operator_mission(const json& mission) -> std::expected<std::vector<MissionStep>, std::string>
{
  if (not mission.is_object() or not mission.contains("steps") or not mission.at("steps").is_array()) {
    return std::unexpected("a mission is an object with a list of 'steps'");
  }
  std::vector<MissionStep> steps;
  for (std::size_t index = 0; index < mission.at("steps").size(); ++index) {
    auto step = parse_step(mission.at("steps").at(index));
    if (not step) { return std::unexpected(std::format("step {}: {}", index + 1, step.error())); }
    steps.push_back(std::move(*step));
  }
  return steps;
}

auto describe_step(const MissionStep& step) -> std::string
{
  return std::visit(
    [](const auto& item) -> std::string {
      using Step = std::decay_t<decltype(item)>;
      if constexpr (std::is_same_v<Step, GearStep>) {
        return std::format("gear {}", item.gear == control::Gear::park ? "park" : "drive");
      } else if constexpr (std::is_same_v<Step, RouteStep>) {
        return std::format("{} {} waypoints{}",
          item.mode == RouteMode::append ? "append" : "replace with",
          point_count(item.request),
          control::is_closed(item.request.closure) ? ", closed" : "");
      } else if constexpr (std::is_same_v<Step, WaitStep>) {
        constexpr std::array names{ "arrived", "parked", "pending", "blocked", "breach", "clear" };
        return std::format("wait for {}", names.at(static_cast<std::size_t>(item.event)));
      } else if constexpr (std::is_same_v<Step, WaitSecondsStep>) {
        return std::format("wait {:.1f} s", item.seconds);
      } else if constexpr (std::is_same_v<Step, AutoApproveStep>) {
        return std::format("auto-approve {}", item.auto_approve ? "on" : "off");
      } else if constexpr (std::is_same_v<Step, ApproveStep>) {
        return item.approve ? "approve" : "reject";
      } else if constexpr (std::is_same_v<Step, EmergencyStopStep>) {
        return item.engage ? "emergency stop" : "release emergency stop";
      } else if constexpr (std::is_same_v<Step, ZonesStep>) {
        return std::format("set {} zones", item.request.zones.size());
      } else if constexpr (std::is_same_v<Step, GnssFaultStep>) {
        const auto lasting = item.duration ? std::format(" for {:.1f} s", *item.duration) : std::string{};
        switch (item.kind) {
        case sim::GnssFaultKind::jump:
          return std::format("GNSS jump of ({:.1f}, {:.1f}) m{}", item.jump.x(), item.jump.y(), lasting);
        case sim::GnssFaultKind::outage:
          return std::format("GNSS outage{}", lasting);
        case sim::GnssFaultKind::fix: {
          constexpr std::array names{ "code_only", "rtk_float", "rtk_fixed" };
          return std::format("GNSS {} fix{}", names.at(static_cast<std::size_t>(item.fix)), lasting);
        }
        }
        return "GNSS fault";
      } else if constexpr (std::is_same_v<Step, SensorsStep>) {
        std::string line = "switch";
        for (const auto& [sensor, on] : item.speaks) {
          line += std::format("{} {} {}", line == "switch" ? "" : ",", to_string(sensor), on ? "on" : "off");
        }
        return line;
      } else {
        return std::format("expect {}", item.traversable ? "traversable" : "impassable");
      }
    },
    step);
}

}// namespace app
