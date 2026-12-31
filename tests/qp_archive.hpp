#pragma once

#include <memory>
#include <string>

#include <Eigen/Dense>

#include "control/condensed_qp.hpp"
#include "control/qp_solver.hpp"

namespace control {

// The answer of a QpSolver to one CondensedQp.
struct QpAnswer
{
  QpStatus status{};
  Eigen::VectorXd inputs;
  Eigen::VectorXd slacks;
  Eigen::VectorXd multipliers;// of the inputs, then of the slacks, then of the rows
};

// An HDF5 file with one group for each QP and its answer, in the layout of the recorded problems of the repo `merit` (its
// docs/problem.md). A limit at ±qp_infinity or past it becomes ±qp_infinity.
// The file holds no times and no attributes, so the same QPs give the same bytes.
class QpArchive
{
public:
  // Replaces a file at `path`. Throws std::runtime_error when it cannot write the file.
  explicit QpArchive(const std::string& path);
  ~QpArchive();
  QpArchive(QpArchive&&) noexcept;
  auto operator=(QpArchive&&) noexcept -> QpArchive&;
  QpArchive(const QpArchive&) = delete;
  auto operator=(const QpArchive&) -> QpArchive& = delete;

  // Throws std::invalid_argument for a status that is not usable, and std::runtime_error for a name that is already in the
  // file or when it cannot write.
  void add(const std::string& name, const CondensedQp& problem, const QpAnswer& answer);

private:
  struct File;
  std::unique_ptr<File> file_;
};

}// namespace control
