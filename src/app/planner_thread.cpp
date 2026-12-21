#include "app/planner_thread.hpp"

#include <exception>
#include <iostream>

namespace app {

PlannerThread::~PlannerThread()
{
  thread_.request_stop();
  wake_.notify_all();
}

void PlannerThread::set_world(AppSettings settings) { change_world(std::move(settings), false); }

void PlannerThread::change_zones(AppSettings settings) { change_world(std::move(settings), true); }

void PlannerThread::change_world(AppSettings settings, bool same_ground)
{
  {
    const std::scoped_lock lock{ mutex_ };
    if (world_) { same_ground = same_ground and world_->same_ground; }
    world_ = World{ .settings = std::move(settings), .same_ground = same_ground };
    if (not same_ground) { readings_.clear(); }
    if (result_) {
      request_ = std::move(result_->request);
      result_.reset();
    }
    interrupted_ = true;
  }
  wake_.notify_all();
}

void PlannerThread::submit(PlanRequest request)
{
  {
    const std::scoped_lock lock{ mutex_ };
    request_ = std::move(request);
    result_.reset();
    superseded_ = true;
    interrupted_ = true;
  }
  wake_.notify_all();
}

void PlannerThread::add_readings(std::vector<costmap::GroundReading> readings)
{
  if (readings.empty()) { return; }
  {
    const std::scoped_lock lock{ mutex_ };
    readings_.insert(readings_.end(), readings.begin(), readings.end());
  }
  wake_.notify_all();
}

void PlannerThread::cancel()
{
  const std::scoped_lock lock{ mutex_ };
  request_.reset();
  result_.reset();
  superseded_ = true;
  interrupted_ = true;
}

auto PlannerThread::take() -> std::optional<PlanResult>
{
  const std::scoped_lock lock{ mutex_ };
  return std::exchange(result_, std::nullopt);
}

void PlannerThread::work(const std::stop_token& stop)
{
  while (true) {
    std::optional<World> world;
    std::vector<costmap::GroundReading> readings;
    std::optional<PlanRequest> request;
    {
      std::unique_lock lock{ mutex_ };
      if (not wake_.wait(lock, stop, [&] { return world_ or not readings_.empty() or request_; })) { return; }
      if (stop.stop_requested()) { return; }
      world = std::exchange(world_, std::nullopt);
      if (not world) { readings = std::exchange(readings_, {}); }
      if (not world and readings.empty()) {
        request = std::exchange(request_, std::nullopt);
        superseded_ = false;
        interrupted_ = false;
      }
    }
    if (world) {
      build_map(*world);
    } else if (not readings.empty()) {
      learn(readings);
    } else {
      answer(std::move(*request), stop);
    }
  }
}

void PlannerThread::build_map(const World& world)
{
  std::optional<PlannerMap> map;
  try {
    map = PlannerMap::build(world.settings);
  } catch (const std::exception& failure) {
    std::cerr << "warning: the planner has no map: " << failure.what() << '\n';
  }
  const std::unique_lock lock{ map_mutex_ };
  if (world.same_ground) {
    planner_.change_zones(std::move(map));
  } else {
    planner_.set_map(std::move(map));
  }
  ++map_version_;
}

void PlannerThread::learn(const std::vector<costmap::GroundReading>& readings)
{
  const std::unique_lock lock{ map_mutex_ };
  if (planner_.add_readings(readings)) { ++map_version_; }
}

void PlannerThread::answer(PlanRequest request, const std::stop_token& stop)
{
  if (not request.sensed_lethal.empty()) {
    const std::unique_lock lock{ map_mutex_ };
    planner_.add_sensed(request.sensed_lethal);
    ++map_version_;
  }
  auto result =
    planner_.plan(std::move(request), [&] { return interrupted_.load() or stop.stop_requested(); });
  const std::scoped_lock lock{ mutex_ };
  if (superseded_) { return; }
  if (interrupted_) {
    // The world changed during the work.
    request_ = std::move(result.request);
  } else {
    result_ = std::move(result);
  }
}

}// namespace app
