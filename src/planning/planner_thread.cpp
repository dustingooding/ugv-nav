#include "planning/planner_thread.hpp"

#include <algorithm>
#include <exception>
#include <iostream>

namespace planning {

PlannerThread::~PlannerThread()
{
  thread_.request_stop();
  wake_.notify_all();
}

void PlannerThread::set_world(PlannerWorld world) { change_world(std::move(world), Keeps::area); }

void PlannerThread::move_to(PlannerWorld world) { change_world(std::move(world), Keeps::nothing); }

void PlannerThread::change_zones(PlannerWorld world)
{
  change_world(std::move(world), Keeps::area_and_ground);
}

void PlannerThread::change_elevation(PlannerWorld world)
{
  change_world(std::move(world), Keeps::area_and_ground);
}

void PlannerThread::change_world(PlannerWorld world, Keeps keeps)
{
  {
    const std::scoped_lock lock{ mutex_ };
    if (world_) { keeps = std::min(keeps, world_->keeps); }
    ground_.reset();
    world_ = NewWorld{ .world = std::move(world), .keeps = keeps };
    if (keeps < Keeps::area_and_ground) { readings_.clear(); }
    if (keeps == Keeps::nothing) { vehicle_.reset(); }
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

void PlannerThread::submit(VerdictRequest request)
{
  {
    const std::scoped_lock lock{ mutex_ };
    verdict_request_ = std::move(request);
    verdict_.reset();
    verdict_superseded_ = true;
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

void PlannerThread::follow(costmap::Point vehicle)
{
  {
    const std::scoped_lock lock{ mutex_ };
    vehicle_ = vehicle;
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
  verdict_request_.reset();
  verdict_.reset();
  verdict_superseded_ = true;
}

auto PlannerThread::take() -> std::optional<PlanResult>
{
  const std::scoped_lock lock{ mutex_ };
  return std::exchange(result_, std::nullopt);
}

auto PlannerThread::take_verdict() -> std::optional<RouteVerdict>
{
  const std::scoped_lock lock{ mutex_ };
  return std::exchange(verdict_, std::nullopt);
}

auto PlannerThread::take_ground() -> std::shared_ptr<const costmap::GroundSnapshot>
{
  const std::scoped_lock lock{ mutex_ };
  return std::exchange(ground_, nullptr);
}

void PlannerThread::work(const std::stop_token& stop)
{
  while (true) {
    std::optional<NewWorld> world;
    std::vector<costmap::GroundReading> readings;
    std::optional<VerdictRequest> verdict_request;
    std::optional<PlanRequest> request;
    std::optional<costmap::Point> vehicle;
    {
      std::unique_lock lock{ mutex_ };
      const auto has_work = [&] { return world_ or not readings_.empty() or verdict_request_ or request_ or vehicle_; };
      if (not wake_.wait(lock, stop, has_work)) { return; }
      if (stop.stop_requested()) { return; }
      world = std::exchange(world_, std::nullopt);
      if (not world) { readings = std::exchange(readings_, {}); }
      if (not world and readings.empty() and verdict_request_) {
        verdict_request = std::exchange(verdict_request_, std::nullopt);
        verdict_superseded_ = false;
      }
      const bool free = not world and readings.empty() and not verdict_request;
      if (free and not request_) { vehicle = std::exchange(vehicle_, std::nullopt); }
      if (free and not vehicle) {
        request = std::exchange(request_, std::nullopt);
        superseded_ = false;
        interrupted_ = false;
      }
    }
    if (world) {
      build_map(*world);
    } else if (not readings.empty()) {
      learn(readings);
    } else if (verdict_request) {
      answer(std::move(*verdict_request));
    } else if (vehicle) {
      widen(planner_.widened_for(*vehicle));
      send_ground(*vehicle);
    } else {
      answer(std::move(*request), stop);
    }
  }
}

void PlannerThread::build_map(const NewWorld& next)
{
  std::optional<PlannerMap> map;
  std::optional<MapArea> area;
  if (next.keeps >= Keeps::area and planner_.map()) { area = planner_.map()->area(); }
  try {
    map = PlannerMap::build(next.world, area);
  } catch (const std::exception& failure) {
    std::cerr << "warning: the planner has no map: " << failure.what() << '\n';
  }
  const std::unique_lock lock{ map_mutex_ };
  if (next.keeps == Keeps::area_and_ground) {
    planner_.change_zones(std::move(map));
  } else {
    planner_.set_map(std::move(map));
  }
  ++map_version_;
}

void PlannerThread::widen(std::optional<PlannerMap> wider)
{
  if (not wider) { return; }
  const std::unique_lock lock{ map_mutex_ };
  planner_.widen(std::move(*wider));
  ++map_version_;
}

void PlannerThread::send_ground(costmap::Point vehicle)
{
  auto ground = planner_.ground_due(vehicle);
  if (not ground) { return; }
  const std::scoped_lock lock{ mutex_ };
  if (not world_) { ground_ = std::move(ground); }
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
  widen(planner_.widened_for(request));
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

void PlannerThread::answer(VerdictRequest request)
{
  auto verdict = planner_.judge(std::move(request));
  const std::scoped_lock lock{ mutex_ };
  if (not verdict_superseded_) { verdict_ = std::move(verdict); }
}

}// namespace planning
