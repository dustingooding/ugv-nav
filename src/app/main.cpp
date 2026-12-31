#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "app/batch_runner.hpp"
#include "app/configuration.hpp"
#include "app/headless_runner.hpp"
#include "app/simulation_server.hpp"
#include "app/surfaces.hpp"
#include "app/terrains.hpp"
#include "config/document.hpp"

namespace {

struct CommandLine
{
  bool headless{ false };
  bool dump_config{ false };
  std::optional<std::string> batch_path;
  std::optional<int> jobs;
  std::string host{ "127.0.0.1" };
  int port{ 8080 };
  std::string web_root{ CONTROLLER_WEB_ROOT };
  app::ConfigSources config_sources{ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} };
  app::HeadlessOptions headless_options{};
  std::optional<std::string> vehicle;
  std::optional<control::GeodeticPosition> datum;
  std::optional<std::string> terrain;
  bool terrain_unaware{ false };
  std::optional<std::string> surface;
  std::optional<std::string> sensor_set;
  std::optional<double> control_rate;
  std::optional<app::AckermannDrive> drive;
  std::optional<app::PlantModel> plant_model;
  std::optional<double> sensing_delay;
  std::optional<double> actuation_delay;
};

void print_usage()
{
  std::cout << "usage: vehicle_sim [options]\n"
               "configuration (applied in this order; the options below then win over it):\n"
               "  --config-dir DIR   directory of settings.json and the preset directories (vehicles/, terrains/, ...)\n"
               "                     (default: config/ of the source tree)\n"
               "  --config FILE      overlay: a document of the same shape, merged over it (repeatable, in order)\n"
               "  --set PATH=VALUE   one value at a dotted path, e.g. vehicles.x_maxx.plant.body.mass=13 (repeatable)\n"
               "  --dump-config      print the resolved configuration, every value stated, and exit\n"
               "visualizer:\n"
               "  --host ADDR        bind address for the visualizer (default 127.0.0.1)\n"
               "  --port N           port for the visualizer (default 8080)\n"
               "  --web DIR          directory containing the web UI\n"
               "session:\n"
               "  --vehicle NAME     vehicle: the name of a file in vehicles/ (f150, warthog, x_maxx, ...)\n"
               "  --drive KIND       drive: direct or guided (behind an ArduRover autopilot, x_maxx only)\n"
               "  --plant NAME       what moves the simulated vehicle: built_in, or mujoco, a body on sprung wheels that can\n"
               "                     tip over (f150 and x_maxx)\n"
               "  --terrain NAME     terrain: the name of a file in terrains/\n"
               "  --terrain-unaware  the controller predicts on flat ground (plant still drives the terrain)\n"
               "  --surface NAME     surface: the name of a file in surfaces/\n"
               "  --sensors NAME     sensor set: the name of a file in sensor_sets/ (default perfect,\n"
               "                     and rtk in the visualizer)\n"
               "  --datum LAT,LON    wgs84 origin of the map (east/north) frame\n"
               "  --seed N           seed of the simulated noise and sensor errors (simulation.seed; wins over --set)\n"
               "  --control-rate HZ  control rate\n"
               "  --sensing-delay S  age of the measurement when the controller reads it\n"
               "  --actuation-delay S  delay from the command to the plant that applies it\n"
               "headless:\n"
               "  --headless         run without the UI and print a report\n"
               "  --scenario NAME    waypoint scenario: the name of a file in scenarios/ (default s_curve)\n"
               "  --heading DEG      heading/speed command instead of a scenario\n"
               "  --speed MPS        commanded speed for --heading (default: the cruise speed of the vehicle)\n"
               "  --laps N           closed course: end after N laps and the start of the next (default 1; 0 = whole\n"
               "                     duration)\n"
               "  --duration S       simulated duration, the upper bound (default 120)\n"
               "  --csv PATH         write control-rate telemetry to a CSV file\n"
               "  --summary PATH     write a one-row CSV summary of the run\n"
               "  --waypoints FILE   JSON waypoints in the map (x/y) or wgs84 (lat/lon) frame; overrides --scenario\n"
               "  --mission FILE     JSON operator mission: gear, routes, approvals and waits, in order; the vehicle\n"
               "                     starts parked; overrides --scenario and --waypoints\n"
               "batch (with the configuration options and --seed only):\n"
               "  --batch FILE       run each entry of a JSON list, and print one line of JSON for each (see\n"
               "                     docs/batch-runs.md); exit code 0 = every run ran, 1 = some could not start\n"
               "  --jobs N           runs at the same time (default 1)\n";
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

auto parse_whole_number(std::string_view flag, std::string_view text, int least) -> int
{
  int value{};
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  if (error != std::errc{} or end != text.data() + text.size() or value < least) {
    throw std::invalid_argument(std::string{ flag } + " must be a whole number >= " + std::to_string(least));
  }
  return value;
}

// A batch states what each run drives, so an option for one run has no meaning beside it.
void refuse_options_beside_batch(std::span<char*> arguments)
{
  constexpr std::array<std::string_view, 6> allowed{ "--batch", "--jobs", "--config-dir", "--config", "--set", "--seed" };
  for (std::size_t i = 1; i < arguments.size(); i += 2) {
    const std::string_view flag{ arguments[i] };
    if (std::ranges::find(allowed, flag) == allowed.end()) {
      throw std::invalid_argument(std::string{ flag } + " does not go with --batch: state it in the runs or with --set");
    }
  }
}

auto parse_command_line(std::span<char*> arguments) -> CommandLine
{
  CommandLine options;
  std::optional<std::string> seed;
  for (std::size_t i = 1; i < arguments.size(); ++i) {
    const std::string_view flag{ arguments[i] };
    const auto next_value = [&]() -> std::string_view {
      if (i + 1 >= arguments.size()) { throw std::invalid_argument("missing value for " + std::string{ flag }); }
      return arguments[++i];
    };

    if (flag == "--headless") {
      options.headless = true;
    } else if (flag == "--config-dir") {
      options.config_sources.root = next_value();
    } else if (flag == "--config") {
      options.config_sources.overlays.emplace_back(next_value());
    } else if (flag == "--set") {
      options.config_sources.assignments.emplace_back(next_value());
    } else if (flag == "--seed") {
      seed = std::string{ next_value() };
    } else if (flag == "--batch") {
      options.batch_path = std::string{ next_value() };
    } else if (flag == "--jobs") {
      options.jobs = parse_whole_number(flag, next_value(), 1);
    } else if (flag == "--dump-config") {
      options.dump_config = true;
    } else if (flag == "--host") {
      options.host = next_value();
    } else if (flag == "--port") {
      options.port = static_cast<int>(parse_number(next_value()));
    } else if (flag == "--web") {
      options.web_root = next_value();
    } else if (flag == "--scenario") {
      options.headless_options.scenario = next_value();
    } else if (flag == "--vehicle") {
      options.vehicle = std::string{ next_value() };
    } else if (flag == "--drive") {
      const auto drive = app::parse_ackermann_drive(next_value());
      if (not drive) { throw std::invalid_argument("--drive must be direct or guided"); }
      options.drive = *drive;
    } else if (flag == "--plant") {
      options.plant_model = app::parse_plant_model(next_value());
      if (not options.plant_model) { throw std::invalid_argument("--plant must be built_in or mujoco"); }
    } else if (flag == "--heading") {
      options.headless_options.heading_deg = parse_number(next_value());
    } else if (flag == "--speed") {
      options.headless_options.speed = parse_number(next_value());
    } else if (flag == "--laps") {
      options.headless_options.laps = parse_whole_number(flag, next_value(), 0);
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
    } else if (flag == "--mission") {
      options.headless_options.mission_path = std::string{ next_value() };
    } else if (flag == "--datum") {
      options.datum = parse_datum(next_value());
    } else if (flag == "--terrain") {
      options.terrain = std::string{ next_value() };
    } else if (flag == "--terrain-unaware") {
      options.terrain_unaware = true;
    } else if (flag == "--surface") {
      options.surface = std::string{ next_value() };
    } else if (flag == "--sensors") {
      options.sensor_set = std::string{ next_value() };
    } else if (flag == "--help" or flag == "-h") {
      print_usage();
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown option " + std::string{ flag });
    }
  }
  if (seed) { options.config_sources.assignments.push_back("simulation.seed=" + *seed); }
  if (options.batch_path) { refuse_options_beside_batch(arguments); }
  if (options.jobs and not options.batch_path) { throw std::invalid_argument("--jobs needs --batch"); }
  return options;
}

// Exit code 0: every run ran.
auto run_batch_file(const CommandLine& options) -> int
{
  const auto runs = app::parse_batch(config::load_document(*options.batch_path));
  const auto base = app::load_configuration_document(options.config_sources);
  (void)app::settings_from_document(base);// refuses a bad value of the common configuration before the first run
  return app::run_batch(base, runs, options.jobs.value_or(1), std::cout) ? 0 : 1;
}

// Applies the session options of the command line over the settings from the configuration files.
void apply_command_line(const CommandLine& options, app::AppSettings& settings)
{
  if (options.vehicle) {
    if (not settings.vehicles.contains(*options.vehicle)) {
      throw std::invalid_argument("unknown vehicle " + *options.vehicle);
    }
    settings.vehicle = *options.vehicle;
  }
  if (options.terrain) {
    if (app::find_terrain(settings.terrains, *options.terrain) == nullptr) {
      throw std::invalid_argument("unknown terrain " + *options.terrain);
    }
    settings.terrain = *options.terrain;
  }
  if (options.surface) {
    if (app::find_surface(settings.surfaces, *options.surface) == nullptr) {
      throw std::invalid_argument("unknown surface " + *options.surface);
    }
    settings.surface = *options.surface;
  }
  if (options.sensor_set) {
    if (app::find_sensor_set(settings.sensor_sets, *options.sensor_set) == nullptr) {
      throw std::invalid_argument("unknown sensor set " + *options.sensor_set);
    }
    settings.sensor_set = *options.sensor_set;
    settings.visualizer_sensor_set = *options.sensor_set;
  }
  if (options.datum) { settings.datum = *options.datum; }
  if (options.control_rate) { settings.simulation.control_period = 1.0 / *options.control_rate; }
  if (options.drive) {
    auto* setup = std::get_if<app::AckermannSetup>(&settings.vehicles.at(settings.vehicle).setup);
    if (*options.drive == app::AckermannDrive::guided and not (setup and setup->drive.has_autopilot)) {
      throw std::invalid_argument("--drive guided needs a vehicle with an autopilot, for example x_maxx");
    }
    if (setup) { setup->drive.kind = *options.drive; }
  }
  if (options.plant_model) { settings.plant_model = *options.plant_model; }
  if (options.sensing_delay) { settings.simulation.sensing_delay = *options.sensing_delay; }
  if (options.actuation_delay) { settings.simulation.actuation_delay = *options.actuation_delay; }
  if (options.terrain_unaware) { settings.terrain_aware_prediction = false; }
}

}// namespace

auto main(int argc, char* argv[]) -> int
{
  try {
    const auto options = parse_command_line(std::span{ argv, static_cast<std::size_t>(argc) });
    if (options.batch_path) { return run_batch_file(options); }
    auto settings = app::load_settings(options.config_sources);
    auto headless_options = options.headless_options;
    if (options.config_sources.root != app::shipped_config_root()) {
      headless_options.config_layers.push_back("dir=" + options.config_sources.root.string());
    }
    for (const auto& overlay : options.config_sources.overlays) { headless_options.config_layers.push_back(overlay.string()); }
    for (const auto& assignment : options.config_sources.assignments) { headless_options.config_layers.push_back(assignment); }
    apply_command_line(options, settings);
    if (options.dump_config) {
      std::cout << app::settings_to_document(settings).dump(2) << '\n';
      return 0;
    }
    if (options.headless) { return app::run_headless(settings, headless_options, std::cout).passed ? 0 : 1; }

    settings.sensor_set = settings.visualizer_sensor_set;
    app::SimulationServer server{ settings, options.web_root };
    return server.run(options.host, options.port) ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << "error: " << error.what() << '\n';
    print_usage();
    return 2;
  }
}
