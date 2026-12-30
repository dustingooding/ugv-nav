#pragma once

#include <memory>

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

  [[nodiscard]] auto model() const -> const mjModel& { return *model_; }
  [[nodiscard]] auto state() -> mjData& { return *state_; }
  [[nodiscard]] auto state() const -> const mjData& { return *state_; }

private:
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
