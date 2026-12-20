#include "control/tipping.hpp"

#include <algorithm>
#include <cmath>
#include <ranges>

namespace control {

namespace {
  auto planar(const Eigen::Isometry3d& pose) -> Eigen::Vector2d { return pose.translation().head<2>(); }
}// namespace

auto support_polygon(const Axles& axles) -> std::vector<Eigen::Vector2d>
{
  return { planar(axles.rear_right), planar(axles.front_right), planar(axles.front_left), planar(axles.rear_left) };
}

auto support_polygon(const Tracks& tracks) -> std::vector<Eigen::Vector2d>
{
  const Eigen::Vector2d half_patch{ tracks.contact_length / 2.0, 0.0 };
  return { planar(tracks.right) - half_patch,
    planar(tracks.right) + half_patch,
    planar(tracks.left) + half_patch,
    planar(tracks.left) - half_patch };
}

auto TippingGeometry::limits() const -> TippingLimits
{
  return { .uphill = std::atan2(behind, height),
    .downhill = std::atan2(ahead, height),
    .sideways = std::atan2(std::min(left, right), height) };
}

auto tipping_geometry(const Chassis& chassis, std::span<const Eigen::Vector2d> support) -> TippingGeometry
{
  const auto xs = support | std::views::transform([](const Eigen::Vector2d& point) { return point.x(); });
  const auto ys = support | std::views::transform([](const Eigen::Vector2d& point) { return point.y(); });
  const Eigen::Vector3d center = chassis.center_of_mass.translation();
  return { .behind = center.x() - std::ranges::min(xs),
    .ahead = std::ranges::max(xs) - center.x(),
    .right = center.y() - std::ranges::min(ys),
    .left = std::ranges::max(ys) - center.y(),
    .height = center.z() };
}

auto tips_over(const TippingGeometry& geometry, const SurfaceGradient& gradient, double yaw) -> std::optional<Tip>
{
  const Eigen::Vector3d normal = Eigen::Vector3d{ -gradient.east, -gradient.north, 1.0 }.normalized();
  const Eigen::Vector3d heading{ std::cos(yaw), std::sin(yaw), 0.0 };
  const Eigen::Vector3d forward = (heading - heading.dot(normal) * normal).normalized();
  const Eigen::Vector3d left = normal.cross(forward);
  const Eigen::Vector3d gravity{ 0.0, 0.0, -1.0 };
  // The line of gravity from the center of mass meets the plane this far from the point below the center of mass.
  const double reach = -geometry.height / gravity.dot(normal);
  const double along = reach * gravity.dot(forward);
  const double across = reach * gravity.dot(left);
  if (along < -geometry.behind) { return Tip::backward; }
  if (along > geometry.ahead) { return Tip::forward; }
  if (across < -geometry.right or across > geometry.left) { return Tip::sideways; }
  return std::nullopt;
}

}// namespace control
