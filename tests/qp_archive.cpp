#include "qp_archive.hpp"

#include <algorithm>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include <hdf5.h>

namespace control {

namespace {
  using RowMajorMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

  // From this size on, the compression of a dataset saves more than its chunk index costs.
  constexpr std::size_t least_compressed_bytes = 1024;
  constexpr unsigned gzip_level = 9;

  void check(herr_t result, const std::string& action)
  {
    if (result < 0) { throw std::runtime_error("HDF5 cannot " + action); }
  }

  // An open HDF5 object, which closes with this handle.
  class Handle
  {
  public:
    using Close = herr_t (*)(hid_t);

    Handle(hid_t id, Close close, const std::string& action) : id_{ id }, close_{ close }
    {
      if (id_ < 0) { throw std::runtime_error("HDF5 cannot " + action); }
    }
    ~Handle() { close_(id_); }
    Handle(const Handle&) = delete;
    auto operator=(const Handle&) -> Handle& = delete;
    Handle(Handle&&) = delete;
    auto operator=(Handle&&) -> Handle& = delete;

    [[nodiscard]] auto id() const -> hid_t { return id_; }

  private:
    hid_t id_;
    Close close_;
  };

  auto properties_without_times(hid_t kind) -> Handle
  {
    return Handle{ [kind] {
                    const hid_t properties = H5Pcreate(kind);
                    H5Pset_obj_track_times(properties, false);
                    return properties;
                  }(),
      H5Pclose,
      "make properties" };
  }

  auto create_file(const std::string& path) -> hid_t
  {
    const auto properties = properties_without_times(H5P_FILE_CREATE);
    // Each dataset has at most one chunk: a small chunk index is enough.
    check(H5Pset_istore_k(properties.id(), 1), "set the size of the chunk index");
    return H5Fcreate(path.c_str(), H5F_ACC_TRUNC, properties.id(), H5P_DEFAULT);
  }

  // The type of the values in memory and in the file.
  struct ValueType
  {
    hid_t memory;
    hid_t file;
  };
  auto type_of(double /*value*/) -> ValueType { return { .memory = H5T_NATIVE_DOUBLE, .file = H5T_IEEE_F64LE }; }
  auto type_of(std::int32_t /*value*/) -> ValueType { return { .memory = H5T_NATIVE_INT32, .file = H5T_STD_I32LE }; }

  void compress(const Handle& properties, const std::vector<hsize_t>& shape)
  {
    check(H5Pset_chunk(properties.id(), static_cast<int>(shape.size()), shape.data()), "set the chunk of a dataset");
    check(H5Pset_shuffle(properties.id()), "shuffle a dataset");
    check(H5Pset_deflate(properties.id(), gzip_level), "compress a dataset");
  }

  // Writes the values in the C order. An empty shape is that of a scalar.
  template<typename Value>
  void write(const Handle& group, const std::string& name, const std::vector<hsize_t>& shape, std::span<const Value> values)
  {
    const Handle space{ shape.empty() ? H5Screate(H5S_SCALAR)
                                      : H5Screate_simple(static_cast<int>(shape.size()), shape.data(), nullptr),
      H5Sclose,
      "make the shape of " + name };
    const auto properties = properties_without_times(H5P_DATASET_CREATE);
    if (values.size_bytes() >= least_compressed_bytes) { compress(properties, shape); }
    const auto type = type_of(Value{});
    const Handle dataset{
      H5Dcreate2(group.id(), name.c_str(), type.file, space.id(), H5P_DEFAULT, properties.id(), H5P_DEFAULT),
      H5Dclose,
      "make the dataset " + name
    };
    check(H5Dwrite(dataset.id(), type.memory, H5S_ALL, H5S_ALL, H5P_DEFAULT, values.data()), "write the dataset " + name);
  }

  template<typename Value> void write_scalar(const Handle& group, const std::string& name, Value value)
  {
    write<Value>(group, name, {}, { &value, 1 });
  }

  template<typename Value> void write_vector(const Handle& group, const std::string& name, const std::vector<Value>& values)
  {
    write<Value>(group, name, { values.size() }, values);
  }

  void write_vector(const Handle& group, const std::string& name, const Eigen::VectorXd& values)
  {
    write<double>(group, name, { static_cast<hsize_t>(values.size()) }, { values.data(), static_cast<std::size_t>(values.size()) });
  }

  void write_matrix(const Handle& group, const std::string& name, const RowMajorMatrix& matrix)
  {
    write<double>(group,
      name,
      { static_cast<hsize_t>(matrix.rows()), static_cast<hsize_t>(matrix.cols()) },
      { matrix.data(), static_cast<std::size_t>(matrix.size()) });
  }

  auto limit(double value) -> double { return std::clamp(value, -qp_infinity, qp_infinity); }
  auto limits(const Eigen::VectorXd& values) -> Eigen::VectorXd { return values.unaryExpr(&limit); }

  void write_rows(const Handle& group, const std::vector<QpRow>& rows)
  {
    std::vector<std::int32_t> expressions;
    std::vector<std::int32_t> slacks;
    std::vector<double> coefficients;
    std::vector<double> lower;
    std::vector<double> upper;
    for (const auto& row : rows) {
      expressions.insert(expressions.end(), { row.first, row.second });
      slacks.push_back(row.slack);
      coefficients.insert(coefficients.end(),
        { row.first_coefficient,
          row.second == QpRow::none ? 0.0 : row.second_coefficient,
          row.slack == QpRow::none ? 0.0 : row.slack_coefficient });
      lower.push_back(limit(row.lower));
      upper.push_back(limit(row.upper));
    }
    write<std::int32_t>(group, "row_expressions", { rows.size(), 2 }, expressions);
    write_vector(group, "row_slack", slacks);
    write<double>(group, "row_coefficients", { rows.size(), 3 }, coefficients);
    write_vector(group, "row_lower", lower);
    write_vector(group, "row_upper", upper);
  }

  auto status_number(QpStatus status) -> std::int32_t
  {
    switch (status) {
    case QpStatus::solved: return 0;
    case QpStatus::solved_inaccurate: return 1;
    case QpStatus::max_iterations: return 2;
    case QpStatus::infeasible:
    case QpStatus::failed: break;
    }
    throw std::invalid_argument(std::string{ "the layout has no number for the status " } + to_string(status));
  }
}// namespace

struct QpArchive::File
{
  Handle handle;
};

QpArchive::QpArchive(const std::string& path)
  : file_{ new File{ .handle{ create_file(path), H5Fclose, "make the file " + path } } }
{}
QpArchive::~QpArchive() = default;
QpArchive::QpArchive(QpArchive&&) noexcept = default;
auto QpArchive::operator=(QpArchive&&) noexcept -> QpArchive& = default;

void QpArchive::add(const std::string& name, const CondensedQp& problem, const QpAnswer& answer)
{
  const auto status = status_number(answer.status);
  const auto properties = properties_without_times(H5P_GROUP_CREATE);
  const Handle group{ H5Gcreate2(file_->handle.id(), name.c_str(), H5P_DEFAULT, properties.id(), H5P_DEFAULT),
    H5Gclose,
    "make the group " + name };
  write_scalar(group, "slack_weight", problem.slack_weight);
  write_matrix(group, "hessian", problem.hessian.triangularView<Eigen::Lower>().toDenseMatrix());
  write_vector(group, "gradient", problem.gradient);
  write_vector(group, "input_lower", limits(problem.input_lower));
  write_vector(group, "input_upper", limits(problem.input_upper));
  write_matrix(group, "forms", problem.forms.transpose());
  write_rows(group, problem.rows);
  write_vector(group, "solution_inputs", answer.inputs);
  write_vector(group, "solution_slacks", answer.slacks);
  write_vector(group, "multipliers", answer.multipliers);
  write_scalar(group, "solver_status", status);
}

}// namespace control
