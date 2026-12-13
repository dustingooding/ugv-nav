#include <charconv>
#include <cmath>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "app/headless_runner.hpp"
#include "app/simulation_server.hpp"
#include "app/surfaces.hpp"
#include "app/terrains.hpp"

namespace {

struct CommandLine
{
  bool headless{ false };
  std::string host{ "127.0.0.1" };
  int port{ 8080 };
  std::string web_root{ CONTROLLER_WEB_ROOT };
  app::HeadlessOptions headless_options{};
  std::optional<control::GeodeticPosition> datum;
  std::optional<std::string> terrain;
  bool terrain_aware{ true };
  std::optional<std::string> surface;
  std::optional<double> control_rate;
  std::optional<app::AckermannDrive> drive;
  std::optional<double> sensing_delay;
  std::optional<double> actuation_delay;
};

void print_usage()
{
  std::cout << "usage: vehicle_sim [options]\n"
               "  --host ADDR        bind address for the visualizer (default "
               "127.0.0.1)\n"
               "  --port N           port for the visualizer (default 8080)\n"
               "  --web DIR          directory containing the web UI\n"
               "  --headless         run without the UI and print a report\n"
               "  --vehicle KIND     headless vehicle: ackermann (default), skid_steer or x_maxx (Traxxas "
               "X-Maxx)\n"
               "  --drive KIND       Ackermann drive: direct (default) or guided (behind an ArduRover autopilot)\n"
               "  --scenario NAME    headless waypoint scenario, all closed loops (s_curve, circuit, "
               "slalom, figure_eight, hairpins)\n"
               "  --heading DEG      headless heading/speed command instead of a "
               "scenario\n"
               "  --speed MPS        commanded speed for --heading (default 8)\n"
               "  --duration S       headless simulated duration (default 120)\n"
               "  --control-rate HZ  control rate (default 20)\n"
               "  --sensing-delay S  age of the measurement when the controller reads it (default 0)\n"
               "  --actuation-delay S  delay from the command to the plant that applies it (default 0)\n"
               "  --csv PATH         headless: write control-rate telemetry to a CSV "
               "file\n"
               "  --summary PATH     headless: write a one-row CSV summary of the run\n"
               "  --waypoints FILE   headless: JSON waypoints in the map (x/y) or "
               "wgs84 (lat/lon) frame; overrides --scenario\n"
               "  --terrain NAME     terrain: flat, rolling_hills, ridge, incline, "
               "crater, steep_hill (default flat)\n"
               "  --terrain-unaware  the controller predicts on flat ground (plant "
               "still drives the terrain)\n"
               "  --surface NAME     surface: dry, wet, ice, mud, ice_patches, "
               "mud_patches (default dry)\n"
               "  --datum LAT,LON    wgs84 origin of the map (east/north) frame "
               "(default Greenwich)\n";
}

auto parse_number(std::string_view text) -> double
{
  double value{};
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  if (error != std::errc{} or end != text.data() + text.size()) { throw std::invalid_argument(std::string{ text }); }
  return value;
}

// A delay in seconds: finite and not negative.
auto parse_delay(std::string_view flag, std::string_view text) -> double
{
  const double delay = parse_number(text);
  if (not(delay >= 0.0) or not std::isfinite(delay)) {
    throw std::invalid_argument(std::string{ flag } + " must not be negative");
  }
  return delay;
}

auto parse_datum(std::string_view text) -> control::GeodeticPosition
{
  const auto comma = text.find(',');
  if (comma == std::string_view::npos) { throw std::invalid_argument("--datum expects LAT,LON"); }
  const control::GeodeticPosition datum{ .latitude_deg = parse_number(text.substr(0, comma)),
    .longitude_deg = parse_number(text.substr(comma + 1)) };
  if (std::abs(datum.latitude_deg) > 90.0 or std::abs(datum.longitude_deg) > 180.0) {
    throw std::invalid_argument("--datum out of range");
  }
  return datum;
}

auto parse_command_line(std::span<char*> arguments) -> CommandLine
{
  CommandLine options;
  for (std::size_t i = 1; i < arguments.size(); ++i) {
    const std::string_view flag{ arguments[i] };
    const auto next_value = [&]() -> std::string_view {
      if (i + 1 >= arguments.size()) { throw std::invalid_argument("missing value for " + std::string{ flag }); }
      return arguments[++i];
    };

    if (flag == "--headless") {
      options.headless = true;
    } else if (flag == "--host") {
      options.host = next_value();
    } else if (flag == "--port") {
      options.port = static_cast<int>(parse_number(next_value()));
    } else if (flag == "--web") {
      options.web_root = next_value();
    } else if (flag == "--scenario") {
      options.headless_options.scenario = next_value();
    } else if (flag == "--vehicle") {
      const auto vehicle = app::parse_vehicle_kind(next_value());
      if (not vehicle) { throw std::invalid_argument("--vehicle must be ackermann, skid_steer or x_maxx"); }
      options.headless_options.vehicle = *vehicle;
    } else if (flag == "--drive") {
      const auto drive = app::parse_ackermann_drive(next_value());
      if (not drive) { throw std::invalid_argument("--drive must be direct or guided"); }
      options.drive = *drive;
    } else if (flag == "--heading") {
      options.headless_options.heading_deg = parse_number(next_value());
    } else if (flag == "--speed") {
      options.headless_options.speed = parse_number(next_value());
    } else if (flag == "--duration") {
      options.headless_options.duration = parse_number(next_value());
    } else if (flag == "--control-rate") {
      options.control_rate = parse_number(next_value());
      if (not(*options.control_rate > 0.0) or not std::isfinite(*options.control_rate)) {
        throw std::invalid_argument("--control-rate must be positive");
      }
    } else if (flag == "--sensing-delay") {
      options.sensing_delay = parse_delay(flag, next_value());
    } else if (flag == "--actuation-delay") {
      options.actuation_delay = parse_delay(flag, next_value());
    } else if (flag == "--summary") {
      options.headless_options.summary_path = std::string{ next_value() };
    } else if (flag == "--csv") {
      options.headless_options.csv_path = std::string{ next_value() };
    } else if (flag == "--waypoints") {
      options.headless_options.waypoints_path = std::string{ next_value() };
    } else if (flag == "--datum") {
      options.datum = parse_datum(next_value());
    } else if (flag == "--terrain") {
      options.terrain = std::string{ next_value() };
      if (not app::find_terrain(*options.terrain)) {
        throw std::invalid_argument("unknown terrain " + *options.terrain);
      }
    } else if (flag == "--terrain-unaware") {
      options.terrain_aware = false;
    } else if (flag == "--surface") {
      options.surface = std::string{ next_value() };
      if (not app::find_surface(*options.surface)) {
        throw std::invalid_argument("unknown surface " + *options.surface);
      }
    } else if (flag == "--help" or flag == "-h") {
      print_usage();
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown option " + std::string{ flag });
    }
  }
  return options;
}

}// namespace

auto main(int argc, char* argv[]) -> int
{
  try {
    const auto options = parse_command_line(std::span{ argv, static_cast<std::size_t>(argc) });
    app::AppSettings settings;
    if (options.datum) { settings.datum = *options.datum; }
    if (options.terrain) { settings.terrain = *options.terrain; }
    if (options.surface) { settings.surface = *options.surface; }
    if (options.control_rate) { settings.simulation.control_period = 1.0 / *options.control_rate; }
    if (options.drive) {
      const bool guided = *options.drive == app::AckermannDrive::guided;
      if (guided and not app::is_ackermann(options.headless_options.vehicle)) {
        throw std::invalid_argument("--drive guided needs an Ackermann vehicle (ackermann or x_maxx)");
      }
      settings.ackermann.drive.kind = *options.drive;
      settings.x_maxx.drive.kind = *options.drive;
    }
    if (options.sensing_delay) { settings.simulation.sensing_delay = *options.sensing_delay; }
    if (options.actuation_delay) { settings.simulation.actuation_delay = *options.actuation_delay; }
    settings.terrain_aware_prediction = options.terrain_aware;
    if (options.headless) { return app::run_headless(settings, options.headless_options); }

    app::SimulationServer server{ settings, options.web_root };
    return server.run(options.host, options.port) ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << "error: " << error.what() << '\n';
    print_usage();
    return 2;
  }
}
