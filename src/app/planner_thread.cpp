#include "app/planner_thread.hpp"

#include <exception>
#include <iostream>

namespace app {

PlannerThread::~PlannerThread()
{
  thread_.request_stop();
  wake_.notify_all();
}

void PlannerThread::set_world(AppSettings settings)
{
  {
    const std::scoped_lock lock{ mutex_ };
    world_ = std::move(settings);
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
    std::optional<AppSettings> world;
    std::optional<PlanRequest> request;
    {
      std::unique_lock lock{ mutex_ };
      if (not wake_.wait(lock, stop, [&] { return world_ or request_; })) { return; }
      if (stop.stop_requested()) { return; }
      world = std::exchange(world_, std::nullopt);
      if (not world) {
        request = std::exchange(request_, std::nullopt);
        superseded_ = false;
        interrupted_ = false;
      }
    }
    if (world) {
      build_map(*world);
    } else {
      answer(std::move(*request), stop);
    }
  }
}

void PlannerThread::build_map(const AppSettings& settings)
{
  std::optional<PlannerMap> map;
  try {
    map = PlannerMap::build(settings);
  } catch (const std::exception& failure) {
    std::cerr << "warning: the planner has no map: " << failure.what() << '\n';
  }
  const std::unique_lock lock{ map_mutex_ };
  planner_.set_map(std::move(map));
  ++map_version_;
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
