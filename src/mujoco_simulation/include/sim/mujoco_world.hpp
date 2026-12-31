#pragma once

#include <algorithm>
#include <concepts>
#include <memory>
#include <utility>

#include <mujoco/mujoco.h>

namespace sim {

// Bodies that MuJoCo moves: the compiled model and its state.
// - One thread at a time uses a world. Different worlds can run in parallel.
// - The same model and forces give the same bits on one processor architecture and one version of MuJoCo.
class MujocoWorld
{
public:
  // Compiles `specification`. Throws std::runtime_error with the message of MuJoCo when it is not valid.
  explicit MujocoWorld(mjSpec& specification);

  // Moves the bodies by one time step of the model. Throws std::runtime_error when MuJoCo gives a warning, for example
  // for a state that is not finite or for too many contacts: the state is then not usable.
  void step();
  // The same step with outside forces: `apply` adds them to `qfrc_applied`, which starts at zero. It sees the contacts,
  // positions and velocities at the start of the step.
  template<std::invocable<MujocoWorld&> Apply> void step(Apply&& apply)
  {
    mj_step1(model_.get(), state_.get());
    std::fill_n(state_->qfrc_applied, model_->nv, 0.0);
    std::forward<Apply>(apply)(*this);
    mj_step2(model_.get(), state_.get());
    throw_on_warning();
  }

  // The numbers of the model may change between steps, for example the heights of the ground. Its structure may not.
  [[nodiscard]] auto model() -> mjModel& { return *model_; }
  [[nodiscard]] auto model() const -> const mjModel& { return *model_; }
  [[nodiscard]] auto state() -> mjData& { return *state_; }
  [[nodiscard]] auto state() const -> const mjData& { return *state_; }

private:
  void throw_on_warning() const;

  struct DeleteModel
  {
    void operator()(mjModel* model) const { mj_deleteModel(model); }
  };
  struct DeleteState
  {
    void operator()(mjData* state) const { mj_deleteData(state); }
  };

  std::unique_ptr<mjModel, DeleteModel> model_;
  std::unique_ptr<mjData, DeleteState> state_;
};

}// namespace sim
