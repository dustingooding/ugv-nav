#include "sim/ground_window.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace sim {

namespace {
  constexpr int height_field = 0;
  constexpr double thickness = 1.0;// [m] of the ground below the lowest height
  constexpr double least_range = 1e-3;// [m] MuJoCo needs a height field with some height
}// namespace

auto GroundWindow::samples_to_edge() const -> int
{
  return static_cast<int>(std::lround(params_.half_size / params_.spacing));
}

void GroundWindow::add_to(mjSpec& specification) const
{
  const int side = 2 * samples_to_edge() + 1;
  const double half_size = samples_to_edge() * params_.spacing;
  auto* field = mjs_addHField(&specification);
  mjs_setName(field->element, "ground");
  field->nrow = side;
  field->ncol = side;
  std::ranges::copy(std::vector{ half_size, half_size, least_range, thickness }, field->size);
  const std::vector<float> level(static_cast<std::size_t>(side) * static_cast<std::size_t>(side), 0.0F);
  mjs_setFloat(field->userdata, level.data(), static_cast<int>(level.size()));

  auto* ground = mjs_addGeom(mjs_findBody(&specification, "world"), nullptr);
  mjs_setName(ground->element, "ground");
  ground->type = mjGEOM_HFIELD;
  mjs_setString(ground->hfieldname, "ground");
}

void GroundWindow::sample(MujocoWorld& world, const control::Terrain& terrain, double x, double y)
{
  const int edge = samples_to_edge();
  const int side = 2 * edge + 1;
  const double middle_column = std::round(x / params_.spacing);
  const double middle_row = std::round(y / params_.spacing);

  std::vector<double> heights;
  heights.reserve(static_cast<std::size_t>(side) * static_cast<std::size_t>(side));
  for (int row = -edge; row <= edge; ++row) {
    for (int column = -edge; column <= edge; ++column) {
      heights.push_back(
        terrain.height((middle_column + column) * params_.spacing, (middle_row + row) * params_.spacing));
    }
  }
  const auto [lowest, highest] = std::ranges::minmax(heights);
  const double range = std::max(highest - lowest, least_range);

  auto& model = world.model();
  model.hfield_size[4 * height_field + 2] = range;
  std::ranges::transform(heights, model.hfield_data + model.hfield_adr[height_field], [&](double height) {
    return static_cast<float>((height - lowest) / range);
  });
  origin_ = { middle_column * params_.spacing, middle_row * params_.spacing, lowest };
}

auto GroundWindow::needs_to_follow(double x, double y) const -> bool
{
  return std::max(std::abs(x - origin_.x()), std::abs(y - origin_.y())) > 0.5 * params_.half_size;
}

}// namespace sim
