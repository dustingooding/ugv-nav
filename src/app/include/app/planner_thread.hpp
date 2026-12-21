#pragma once

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <stop_token>
#include <thread>
#include <utility>

#include "app/app_settings.hpp"
#include "app/route_planner.hpp"

namespace app {

// A planner in its own thread, as on a vehicle, where the control cycle does not wait for the planner. The control side
// submits a request, drives on, and takes the answer when it is there. The two sides share no object: they exchange
// PlanRequest and PlanResult, which a link between two processes can carry too.
// - The planner works on one request at a time. A new request ends the work on the one before.
// - A change of the world (the settings that the map comes from) builds the map again and starts the request again, also when its answer
//   waits to be taken.
class PlannerThread
{
public:
  PlannerThread() : thread_{ [this](const std::stop_token& stop) { work(stop); } } {}
  ~PlannerThread();

  PlannerThread(const PlannerThread&) = delete;
  auto operator=(const PlannerThread&) -> PlannerThread& = delete;

  // Builds the planner's map from `settings`.
  void set_world(AppSettings settings);
  // Builds the map again for a change of the zones in `settings`. It keeps the ground that the vehicle sensed.
  void change_zones(AppSettings settings);
  void submit(PlanRequest request);
  // Puts what the vehicle measured of the ground onto the map, between the work on requests. A message stream: the
  // control side sends the readings as the vehicle makes them. A new world drops the readings not yet put on the map.
  void add_readings(std::vector<costmap::GroundReading> readings);
  // Ends the work on the request, with no answer.
  void cancel();
  // The answer to the last request, once.
  auto take() -> std::optional<PlanResult>;

  // Changes when the map changes.
  [[nodiscard]] auto map_version() const -> int { return map_version_; }
  // Calls `read` with the map and its version. The map does not change during the call.
  template<typename Read> auto read_map(Read read) const
  {
    const std::shared_lock lock{ map_mutex_ };
    return read(planner_.map(), map_version_.load());
  }

private:
  void work(const std::stop_token& stop);
  struct World
  {
    AppSettings settings;
    bool same_ground{};// only the zones changed
  };
  void change_world(AppSettings settings, bool same_ground);
  void build_map(const World& world);
  void answer(PlanRequest request, const std::stop_token& stop);
  void learn(const std::vector<costmap::GroundReading>& readings);

  // The planner's thread changes the map, under map_mutex_. It reads the map without the lock.
  mutable std::shared_mutex map_mutex_;
  RoutePlanner planner_;
  std::atomic<int> map_version_{ 0 };

  std::mutex mutex_;// guards the members below
  std::condition_variable_any wake_;
  std::optional<World> world_;
  std::optional<PlanRequest> request_;
  std::optional<PlanResult> result_;
  std::vector<costmap::GroundReading> readings_;
  bool superseded_{ false };// the request in work is no longer wanted
  std::atomic<bool> interrupted_{ false };// the work on the request must end now

  std::jthread thread_;// last: it uses the members above
};

}// namespace app
