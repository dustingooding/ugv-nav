#include "sim/mujoco_world.hpp"

#include <algorithm>
#include <iterator>
#include <mutex>
#include <stdexcept>
#include <string>

namespace sim {

namespace {
  // MuJoCo prints each warning and appends it to a file in the working directory. MujocoWorld reads the warnings from
  // the state instead.
  void silence_warnings()
  {
    static std::once_flag silenced;
    std::call_once(silenced, [] { mju_user_warning = [](const char*) {}; });
  }
}// namespace

MujocoWorld::MujocoWorld(mjSpec& specification)
{
  silence_warnings();
  // Without this flag, MuJoCo puts a state that is not finite back to the start and goes on.
  specification.option.disableflags |= mjDSBL_AUTORESET;
  model_.reset(mj_compile(&specification, nullptr));
  if (not model_) {
    throw std::runtime_error{ std::string{ "MuJoCo cannot compile the model: " } + mjs_getError(&specification) };
  }
  state_.reset(mj_makeData(model_.get()));
  if (not state_) { throw std::runtime_error{ "MuJoCo cannot make the state of the model" }; }
}

void MujocoWorld::step()
{
  mj_step(model_.get(), state_.get());
  throw_on_warning();
}

void MujocoWorld::throw_on_warning() const
{
  const auto& warnings = state_->warning;
  const auto* found = std::ranges::find_if(warnings, [](const mjWarningStat& warning) { return warning.number > 0; });
  if (found == std::end(warnings)) { return; }
  const auto type = static_cast<int>(std::distance(std::begin(warnings), found));
  throw std::runtime_error{ "MuJoCo at " + std::to_string(state_->time)
                            + " s: " + mju_warningText(type, static_cast<std::size_t>(found->lastinfo)) };
}

}// namespace sim
