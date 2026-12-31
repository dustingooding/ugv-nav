#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <hdf5.h>

#include "qp_archive.hpp"

namespace {
constexpr double infinity = std::numeric_limits<double>::infinity();
using Shape = std::vector<hsize_t>;
using Numbers = std::vector<double>;
using Integers = std::vector<std::int32_t>;

// A path for one test, whose file goes away with it.
class TemporaryFile
{
public:
  explicit TemporaryFile(const std::string& name) : path_{ std::filesystem::temp_directory_path() / name } {}
  ~TemporaryFile() { std::filesystem::remove(path_); }
  TemporaryFile(const TemporaryFile&) = delete;
  auto operator=(const TemporaryFile&) -> TemporaryFile& = delete;
  [[nodiscard]] auto path() const -> std::string { return path_.string(); }

private:
  std::filesystem::path path_;
};

// Two inputs, one form and one slack. The upper triangle of the Hessian holds a value that does not count.
auto known_problem() -> control::CondensedQp
{
  control::CondensedQp problem{ .hessian = Eigen::Matrix2d{ { 2.0, 99.0 }, { 0.5, 3.0 } },
    .gradient = Eigen::Vector2d{ -1.0, 4.0 },
    .input_lower = Eigen::Vector2d{ -1.5, -infinity },
    .input_upper = Eigen::Vector2d{ 1.5, infinity },
    .forms = Eigen::MatrixXd(2, 1),
    .rows = {},
    .slack_count = 1,
    .slack_weight = 1000.0 };
  problem.forms << 0.25, -0.75;
  // The second row has coefficients of a second expression and a slack that it does not use.
  problem.rows = { { .first = 0,
                     .first_coefficient = 1.0,
                     .second = 2,
                     .second_coefficient = -2.0,
                     .slack = 0,
                     .slack_coefficient = -1.0,
                     .upper = 7.0 },
    { .first = 1, .first_coefficient = 0.5, .second_coefficient = 8.0, .slack_coefficient = 9.0, .lower = -3.0, .upper = 2e30 } };
  return problem;
}

auto known_answer() -> control::QpAnswer
{
  return { .status = control::QpStatus::max_iterations,
    .inputs = Eigen::Vector2d{ 0.125, -0.5 },
    .slacks = Eigen::VectorXd::Constant(1, 0.0625),
    .multipliers = Eigen::Vector<double, 5>{ 10.0, 0.0, -20.0, 30.0, -40.0 } };
}

struct Dataset
{
  Shape shape;
  bool has_file_type{};
  bool compressed{};
  Numbers numbers;
};

// Reads a dataset as numbers. `file_type` is the type that the layout states.
auto read(const std::string& path, const std::string& name, hid_t file_type) -> Dataset
{
  const hid_t file = H5Fopen(path.c_str(), H5F_ACC_RDONLY, H5P_DEFAULT);
  const hid_t dataset = H5Dopen2(file, name.c_str(), H5P_DEFAULT);
  REQUIRE(dataset >= 0);
  const hid_t space = H5Dget_space(dataset);
  const hid_t type = H5Dget_type(dataset);
  const hid_t properties = H5Dget_create_plist(dataset);

  Dataset result{ .shape = Shape(static_cast<std::size_t>(H5Sget_simple_extent_ndims(space))),
    .has_file_type = H5Tequal(type, file_type) > 0,
    .compressed = H5Pget_layout(properties) == H5D_CHUNKED,
    .numbers = Numbers(static_cast<std::size_t>(H5Sget_simple_extent_npoints(space))) };
  H5Sget_simple_extent_dims(space, result.shape.data(), nullptr);
  CHECK(H5Dread(dataset, H5T_NATIVE_DOUBLE, H5S_ALL, H5S_ALL, H5P_DEFAULT, result.numbers.data()) >= 0);

  H5Pclose(properties);
  H5Tclose(type);
  H5Sclose(space);
  H5Dclose(dataset);
  H5Fclose(file);
  return result;
}

void check_numbers(const std::string& path, const std::string& name, const Shape& shape, const Numbers& expected)
{
  INFO(name);
  const auto dataset = read(path, "known/" + name, H5T_IEEE_F64LE);
  CHECK(dataset.has_file_type);
  CHECK(dataset.shape == shape);
  CHECK(dataset.numbers == expected);
}

void check_integers(const std::string& path, const std::string& name, const Shape& shape, const Integers& expected)
{
  INFO(name);
  const auto dataset = read(path, "known/" + name, H5T_STD_I32LE);
  CHECK(dataset.has_file_type);
  CHECK(dataset.shape == shape);
  CHECK(dataset.numbers == Numbers(expected.begin(), expected.end()));
}

auto member_count(const std::string& path, const std::string& group) -> hsize_t
{
  const hid_t file = H5Fopen(path.c_str(), H5F_ACC_RDONLY, H5P_DEFAULT);
  H5G_info_t info{};
  CHECK(H5Gget_info_by_name(file, group.c_str(), &info, H5P_DEFAULT) >= 0);
  H5Fclose(file);
  return info.nlinks;
}
}// namespace

TEST_CASE("The archive holds a QP and its answer in the layout of merit", "[qp][archive]")
{
  const TemporaryFile file{ "qp_archive_layout.h5" };
  control::QpArchive{ file.path() }.add("known", known_problem(), known_answer());

  check_numbers(file.path(), "slack_weight", {}, { 1000.0 });
  check_numbers(file.path(), "hessian", { 2, 2 }, { 2.0, 0.0, 0.5, 3.0 });
  check_numbers(file.path(), "gradient", { 2 }, { -1.0, 4.0 });
  check_numbers(file.path(), "input_lower", { 2 }, { -1.5, -1e30 });
  check_numbers(file.path(), "input_upper", { 2 }, { 1.5, 1e30 });
  check_numbers(file.path(), "forms", { 1, 2 }, { 0.25, -0.75 });
  check_integers(file.path(), "row_expressions", { 2, 2 }, { 0, 2, 1, -1 });
  check_integers(file.path(), "row_slack", { 2 }, { 0, -1 });
  check_numbers(file.path(), "row_coefficients", { 2, 3 }, { 1.0, -2.0, -1.0, 0.5, 0.0, 0.0 });
  check_numbers(file.path(), "row_lower", { 2 }, { -1e30, -3.0 });
  check_numbers(file.path(), "row_upper", { 2 }, { 7.0, 1e30 });
  check_numbers(file.path(), "solution_inputs", { 2 }, { 0.125, -0.5 });
  check_numbers(file.path(), "solution_slacks", { 1 }, { 0.0625 });
  check_numbers(file.path(), "multipliers", { 5 }, { 10.0, 0.0, -20.0, 30.0, -40.0 });
  check_integers(file.path(), "solver_status", {}, { 2 });
  CHECK(member_count(file.path(), "known") == 15);
}

TEST_CASE("The archive holds each form in a row, and compresses a large dataset", "[qp][archive]")
{
  const TemporaryFile file{ "qp_archive_large.h5" };
  constexpr int inputs = 12;
  constexpr int forms = 20;
  auto problem = known_problem();
  problem.forms = Eigen::MatrixXd::NullaryExpr(inputs, forms, [](Eigen::Index input, Eigen::Index form) {
    return static_cast<double>(form * inputs + input);
  });
  Numbers expected(static_cast<std::size_t>(inputs * forms));
  for (std::size_t i = 0; i < expected.size(); ++i) { expected[i] = static_cast<double>(i); }

  control::QpArchive{ file.path() }.add("known", problem, known_answer());

  check_numbers(file.path(), "forms", { forms, inputs }, expected);
  CHECK(read(file.path(), "known/forms", H5T_IEEE_F64LE).compressed);
  CHECK_FALSE(read(file.path(), "known/gradient", H5T_IEEE_F64LE).compressed);
}

TEST_CASE("The archive holds one group for each QP", "[qp][archive]")
{
  const TemporaryFile file{ "qp_archive_groups.h5" };
  {
    control::QpArchive archive{ file.path() };
    archive.add("first", known_problem(), known_answer());
    archive.add("second", known_problem(), known_answer());
  }

  CHECK(member_count(file.path(), "/") == 2);
}

TEST_CASE("The archive does not take an answer that is not usable", "[qp][archive]")
{
  const TemporaryFile file{ "qp_archive_status.h5" };
  control::QpArchive archive{ file.path() };
  auto answer = known_answer();

  for (const auto status : { control::QpStatus::infeasible, control::QpStatus::failed }) {
    answer.status = status;
    CHECK_THROWS_AS(archive.add("known", known_problem(), answer), std::invalid_argument);
  }
}
