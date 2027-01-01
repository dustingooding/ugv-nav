// Records QPs that the MPC solves in simulated drives, with the answers of the solver, in one HDF5 file (see QpArchive).
// Usage: record_qps <file> [<vehicle>_<situation>=<count> ...]
// Without requests, it records the default set, which has no `inaccurate` QP. The situations are:
//   cold        solved from a cold start.
//   warm        solved from a warm start, and no row is active.
//   active      solved from a warm start with active rows, and the soft limits hold.
//   soft        solved, and a soft limit is broken: a slack is above zero.
//   inaccurate  the solver ignored violations at the level of rounding.
//   cap         stopped at the cap on the iterations. The drives have a cap of their own, below the one of the vehicles, which
//               no known QP reaches. The check is off, so the vehicle drives on such a point.
// It drives through the combinations of terrain, scenario and surface until it has all QPs or no combination is left. Few
// QPs come from one drive, at different times. Drives that start on the same ground solve the same QPs there: it records
// each QP once.

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <format>
#include <map>
#include <optional>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "app/app_settings.hpp"
#include "app/configuration.hpp"
#include "app/scenarios.hpp"
#include "qp_archive.hpp"

namespace {

struct Situation
{
  std::string_view name;
  int default_count{};// for each vehicle
  int most_per_drive{};
  bool at_any_time{};// not only after the time of the drive to look from
};

constexpr std::array situations{
  Situation{ .name = "cold", .default_count = 3, .most_per_drive = 1, .at_any_time = true },
  Situation{ .name = "warm", .default_count = 3, .most_per_drive = 1 },
  Situation{ .name = "active", .default_count = 5, .most_per_drive = 1 },
  Situation{ .name = "soft", .default_count = 6, .most_per_drive = 1 },
  Situation{ .name = "inaccurate", .default_count = 0, .most_per_drive = 2, .at_any_time = true },
  Situation{ .name = "cap", .default_count = 15, .most_per_drive = 3, .at_any_time = true },
};
constexpr std::array vehicles{ "f150", "x_maxx", "warthog" };
constexpr int iteration_cap = 100;
constexpr double broken_limit = 1e-4;// a slack above it is not only rounding
constexpr double longest_drive = 60.0;// [s]
constexpr double latest_look = 40.0;// [s]
constexpr double time_between_qps = 1.0;// [s] of one situation in one drive

auto find_situation(std::string_view name) -> const Situation&
{
  const auto* found = std::ranges::find(situations, name, &Situation::name);
  if (found == situations.end()) { throw std::invalid_argument(std::format("there is no situation {}", name)); }
  return *found;
}

auto situation_of(const control::CondensedQp& problem, const control::QpAnswer& answer, bool cold) -> const Situation&
{
  const auto row_multipliers = answer.multipliers.tail(problem.row_count()).array();
  const bool breaks_soft_limits = answer.slacks.size() > 0 and answer.slacks.maxCoeff() > broken_limit;
  if (answer.status == control::QpStatus::max_iterations) { return find_situation("cap"); }
  if (answer.status == control::QpStatus::solved_inaccurate) { return find_situation("inaccurate"); }
  if (cold) { return find_situation("cold"); }
  if (breaks_soft_limits) { return find_situation("soft"); }
  return find_situation((row_multipliers != 0.0).any() ? "active" : "warm");
}

// The QPs that are still to record for each vehicle and situation: "<vehicle>_<situation>" and their count.
using Requests = std::map<std::string, int>;

// Chooses the QPs to record.
class Recorder
{
public:
  Recorder(control::QpArchive archive, Requests requests)
    : archive_{ std::move(archive) }, missing_{ std::move(requests) }
  {}

  void start_drive(const std::string& vehicle, double look_from)
  {
    vehicle_ = vehicle;
    look_from_ = look_from;
    drive_.clear();
  }

  void observe(const control::CondensedQp& problem, const control::QpAnswer& answer, bool cold, double time)
  {
    ++solves_;
    capped_ += answer.status == control::QpStatus::max_iterations ? 1 : 0;
    const auto& situation = situation_of(problem, answer, cold);
    const auto kind = std::format("{}_{}", vehicle_, situation.name);
    const auto missing = missing_.find(kind);
    if (missing == missing_.end() or missing->second == 0) { return; }
    if (not situation.at_any_time and time < look_from_) { return; }
    auto& taken = drive_[kind];
    if (taken.count >= situation.most_per_drive or (taken.count > 0 and time < taken.last + time_between_qps)) { return; }
    if (std::ranges::contains(recorded_gradients_, problem.gradient)) { return; }

    archive_.add(std::format("{}_{:03}", kind, ++recorded_[kind]), problem, answer);
    recorded_gradients_.push_back(problem.gradient);
    --missing->second;
    taken = { .count = taken.count + 1, .last = time };
  }

  [[nodiscard]] auto wants(const std::string& vehicle) const -> bool
  {
    return std::ranges::any_of(
      missing_, [&](const auto& entry) { return entry.first.starts_with(vehicle + "_") and entry.second > 0; });
  }

  void print_summary() const
  {
    for (const auto& [kind, missing] : missing_) {
      const auto recorded = recorded_.find(kind);
      std::printf("%-20s %3d recorded, %d not found\n", kind.c_str(), recorded == recorded_.end() ? 0 : recorded->second, missing);
    }
    std::printf("%ld solves, %ld at the cap\n", solves_, capped_);
  }

private:
  struct Taken
  {
    int count{};
    double last{};// [s]
  };

  control::QpArchive archive_;
  Requests missing_;
  std::map<std::string, int> recorded_;
  std::vector<Eigen::VectorXd> recorded_gradients_;// two QPs with the same gradient are the same QP
  std::string vehicle_;
  double look_from_{};
  std::map<std::string, Taken> drive_;
  long solves_{};
  long capped_{};
};

// The controller of a vehicle, which shows each QP that it solves to a recorder.
template<typename Controller> class WatchedController : public Controller
{
public:
  WatchedController(Controller controller, Recorder& recorder) : Controller{ std::move(controller) }, recorder_{ &recorder } {}

  auto compute(const control::ControlRequest& request) -> control::ControllerOutput
  {
    auto output = Controller::compute(request);
    if (request.reference.tracking == control::TrackingMode::hold or not is_usable(output.diagnostics)) {
      warm_sizes_.reset();
      return output;
    }
    const auto& problem = this->qp();
    const auto& solver = this->qp_solver();
    const std::pair sizes{ problem.variable_count(), problem.row_count() };
    recorder_->observe(problem,
      { .status = output.diagnostics.status,
        .inputs = solver.inputs(),
        .slacks = solver.slacks(),
        .multipliers = solver.multipliers() },
      warm_sizes_ != sizes,
      request.time);
    warm_sizes_ = sizes;
    return output;
  }

  void reset()
  {
    Controller::reset();
    warm_sizes_.reset();
  }

private:
  Recorder* recorder_;
  std::optional<std::pair<int, int>> warm_sizes_;// the sizes of the last QP, when the solver has its working set
};

template<typename Vehicle, typename Plant>
using WatchedSimulation = sim::
  ClosedLoopSimulation<Plant, WatchedController<typename Vehicle::Controller>, typename Vehicle::GroundEstimator, typename Vehicle::Drive>;
using WatchedAckermann = WatchedSimulation<app::AckermannVehicle, sim::AckermannPlant>;
using WatchedSkidSteer = WatchedSimulation<app::SkidSteerVehicle, sim::SkidSteerPlant>;

}// namespace

template<> struct app::VehicleTypeOfSimulation<WatchedAckermann>
{
  using type = app::AckermannVehicle;
};
template<> struct app::VehicleTypeOfSimulation<WatchedSkidSteer>
{
  using type = app::SkidSteerVehicle;
};

namespace {

template<typename Simulation> auto make_simulation(const app::AppSettings& settings, Recorder& recorder) -> Simulation
{
  using Vehicle = app::VehicleTypeOf<Simulation>;
  using Plant = std::remove_cvref_t<decltype(std::declval<Simulation>().plant())>;
  const auto& setup = app::setup_for<Simulation>(settings);
  const auto drive = [&] {
    if constexpr (std::is_same_v<Vehicle, app::SkidSteerVehicle>) {
      return typename Vehicle::Drive{ setup.drive };
    } else {
      return typename Vehicle::Drive{};
    }
  }();
  Simulation simulation{ app::simulation_config(settings, setup),
    Plant{ app::simulated_plant(setup), {}, app::active_terrain(settings), app::active_surface(settings) },
    WatchedController{ typename Vehicle::Controller{ app::prediction_model(setup), setup.mpc }, recorder },
    typename Vehicle::GroundEstimator{ app::prediction_model(setup), app::ground_estimator_config<Vehicle>(setup) },
    drive };
  if constexpr (std::is_same_v<Vehicle, app::AckermannVehicle>) {
    simulation.set_command_gate(app::direct_gate_limits(setup, simulation.config().control_period));
  }
  app::install_local_ground(simulation, settings);
  app::install_local_map(simulation, settings);
  app::install_zones(simulation, settings);
  app::install_ground_recorder(simulation, settings);
  return simulation;
}

template<typename Simulation>
void drive(const app::AppSettings& settings, const app::Scenario& scenario, Recorder& recorder)
{
  auto simulation = make_simulation<Simulation>(settings, recorder);
  simulation.reset(app::start_pose(scenario));
  control::Course route{ scenario.waypoints, scenario.closure, simulation.speed_profile() };
  route.set_most_offset(scenario.most_offset);
  simulation.follow_course(std::move(route));
  while (simulation.time() < longest_drive) {
    simulation.step();
    (void)simulation.take_ground_readings();
    if (simulation.mission()->completed() and simulation.plant().state().speed < 0.05) { break; }
  }
}

struct Combination
{
  std::string terrain;
  std::string surface;
  app::Scenario scenario;
};

// All combinations, mixed, so that the first drives already differ in all three parts.
auto combinations(const app::AppSettings& settings) -> std::vector<Combination>
{
  std::vector<Combination> all;
  for (const auto& terrain : settings.terrains) {
    for (const auto& surface : settings.surfaces) {
      for (const auto& scenario : settings.scenarios) {
        all.push_back({ .terrain = terrain.name, .surface = surface.name, .scenario = scenario });
      }
    }
  }
  std::ranges::shuffle(all, std::mt19937{ 1 });
  return all;
}

auto default_requests() -> Requests
{
  Requests requests;
  for (const auto* vehicle : vehicles) {
    for (const auto& situation : situations) {
      if (situation.default_count > 0) { requests[std::format("{}_{}", vehicle, situation.name)] = situation.default_count; }
    }
  }
  return requests;
}

auto is_known(std::string_view kind) -> bool
{
  return std::ranges::any_of(vehicles, [&](const char* vehicle) {
    return std::ranges::any_of(
      situations, [&](const Situation& situation) { return kind == std::format("{}_{}", vehicle, situation.name); });
  });
}

// Reads requests of the form <vehicle>_<situation>=<count>.
auto parse_requests(std::span<char*> arguments) -> Requests
{
  Requests requests;
  for (const std::string_view argument : arguments) {
    const auto equals = argument.find('=');
    const auto kind = argument.substr(0, equals);
    const auto count_text = equals == std::string_view::npos ? std::string_view{} : argument.substr(equals + 1);
    int count{};
    const auto parsed = std::from_chars(count_text.data(), count_text.data() + count_text.size(), count);
    const bool known = is_known(kind);
    if (not known or count < 1 or parsed.ptr != count_text.data() + count_text.size()) {
      throw std::invalid_argument(std::format("expected <vehicle>_<situation>=<count>, not {}", argument));
    }
    requests[std::string{ kind }] = count;
  }
  return requests;
}

// The shipped settings, with the cap of the recorder and without the check of the solutions.
auto recorder_settings() -> app::AppSettings
{
  std::vector<std::string> assignments;
  for (const auto* vehicle : vehicles) {
    assignments.push_back(std::format("vehicles.{}.mpc.solver.max_iterations={}", vehicle, iteration_cap));
    assignments.push_back(std::format("vehicles.{}.mpc.qp_check.enabled=false", vehicle));
  }
  return app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = assignments });
}

void record_vehicle(app::AppSettings settings, const std::string& vehicle, Recorder& recorder)
{
  settings.vehicle = vehicle;
  std::mt19937 random{ 1 };
  std::uniform_real_distribution<double> look_from{ 1.0, latest_look };
  for (const auto& combination : combinations(settings)) {
    if (not recorder.wants(vehicle)) { return; }
    settings.terrain = combination.terrain;
    settings.surface = combination.surface;
    recorder.start_drive(vehicle, look_from(random));
    if (vehicle == "warthog") {
      drive<WatchedSkidSteer>(settings, combination.scenario, recorder);
    } else {
      drive<WatchedAckermann>(settings, combination.scenario, recorder);
    }
  }
}

}// namespace

auto main(int argc, char** argv) -> int
try {
  if (argc < 2) { throw std::invalid_argument("usage: record_qps <file> [<vehicle>_<situation>=<count> ...]"); }
  const auto requests = argc > 2 ? parse_requests(std::span{ argv + 2, argv + argc }) : default_requests();
  Recorder recorder{ control::QpArchive{ argv[1] }, requests };
  const auto settings = recorder_settings();
  for (const auto* vehicle : vehicles) { record_vehicle(settings, vehicle, recorder); }
  recorder.print_summary();
  return EXIT_SUCCESS;
} catch (const std::exception& error) {
  std::fprintf(stderr, "error: %s\n", error.what());
  return EXIT_FAILURE;
}
