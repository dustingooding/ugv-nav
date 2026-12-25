#pragma once

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <stop_token>
#include <thread>
#include <utility>

#include "planning/planner_world.hpp"
#include "planning/route_planner.hpp"

namespace planning {

// A planner in its own thread, as on a vehicle, where the control cycle does not wait for the planner. The control side
// submits a request, drives on, and takes the answer when it is there. The two sides share no object: they exchange
// messages (PlanRequest and PlanResult, VerdictRequest and RouteVerdict), which a link between two processes can carry
// too.
// - The planner works on one request at a time. A new request ends the work on the one before.
// - A verdict request does not end the work on the request for a route. Its answer comes after that work.
// - A change of the world (see PlannerWorld) builds the map again and starts the request again, also when its answer waits
//   to be taken.
class PlannerThread
{
public:
  PlannerThread() : thread_{ [this](const std::stop_token& stop) { work(stop); } } {}
  ~PlannerThread();

  PlannerThread(const PlannerThread&) = delete;
  auto operator=(const PlannerThread&) -> PlannerThread& = delete;

  // Builds the planner's map from `world`. It keeps the area of the map before, because the route and the vehicle are
  // still there, but not the ground that the vehicle sensed and learned.
  void set_world(PlannerWorld world);
  // Builds the map from `world` over its first area: the vehicle is at another place on the earth.
  void move_to(PlannerWorld world);
  // Builds the map again for a change of the zones in `world`, or for the elevation of more ground. It keeps the
  // area of the map and the ground that the vehicle sensed.
  void change_zones(PlannerWorld world);
  void change_elevation(PlannerWorld world);
  void submit(PlanRequest request);
  void submit(VerdictRequest request);
  // Puts what the vehicle measured of the ground onto the map, between the work on requests. A message stream: the
  // control side sends the readings as the vehicle makes them. A new world drops the readings not yet put on the map.
  void add_readings(std::vector<costmap::GroundReading> readings);
  // Says where the vehicle is, so that the map covers the ground around it, and so that the vehicle gets the ground for
  // its local map (see take_ground). The map covers a request by itself.
  void follow(costmap::Point vehicle);
  // Ends the work on the requests, with no answer.
  void cancel();
  // The answer to the last request, once.
  auto take() -> std::optional<PlanResult>;
  // The answer to the last verdict request, once.
  auto take_verdict() -> std::optional<RouteVerdict>;
  // The last ground snapshot for the local map of the vehicle, once (see RoutePlanner::ground_due). Null when there is no
  // new one. A new world drops the snapshots of the world before.
  auto take_ground() -> std::shared_ptr<const costmap::GroundSnapshot>;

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
  // What stays of the map before when the world changes, from the least to the most.
  enum class Keeps {
    nothing,// the vehicle is at another place
    area,// the ground changed
    area_and_ground// what the vehicle knows of the ground stays true
  };
  struct NewWorld
  {
    PlannerWorld world;
    Keeps keeps{ Keeps::nothing };
  };
  void change_world(PlannerWorld world, Keeps keeps);
  void build_map(const NewWorld& next);
  void answer(PlanRequest request, const std::stop_token& stop);
  void answer(VerdictRequest request);
  void learn(const std::vector<costmap::GroundReading>& readings);
  void widen(std::optional<PlannerMap> wider);
  void send_ground(costmap::Point vehicle);

  // The planner's thread changes the map, under map_mutex_. It reads the map without the lock.
  mutable std::shared_mutex map_mutex_;
  RoutePlanner planner_;
  std::atomic<int> map_version_{ 0 };

  std::mutex mutex_;// guards the members below
  std::condition_variable_any wake_;
  std::optional<NewWorld> world_;
  std::optional<PlanRequest> request_;
  std::optional<PlanResult> result_;
  std::optional<VerdictRequest> verdict_request_;
  std::optional<RouteVerdict> verdict_;
  bool verdict_superseded_{ false };// the verdict request in work is no longer wanted
  std::shared_ptr<const costmap::GroundSnapshot> ground_;// not yet taken
  std::vector<costmap::GroundReading> readings_;
  std::optional<costmap::Point> vehicle_;// where the vehicle is, not yet checked against the map
  bool superseded_{ false };// the request in work is no longer wanted
  std::atomic<bool> interrupted_{ false };// the work on the request must end now

  std::jthread thread_;// last: it uses the members above
};

}// namespace planning
