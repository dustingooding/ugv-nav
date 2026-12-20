#pragma once

#include <optional>
#include <span>
#include <vector>

#include <Eigen/Dense>

#include "control/chassis.hpp"
#include "control/terrain.hpp"

namespace control {

// The ground contacts of the wheels in the x-y plane of base_link, in order around the vehicle: rear right, front right,
// front left, rear left.
auto support_polygon(const Axles& axles) -> std::vector<Eigen::Vector2d>;
// The corners of the track patches in the x-y plane of base_link, in the same order.
auto support_polygon(const Tracks& tracks) -> std::vector<Eigen::Vector2d>;

// [rad] The slope angles at which the vehicle tips: facing uphill (over its rear edge), facing downhill (over its front
// edge), and across the slope (over its downhill side, the nearer of the two sides).
struct TippingLimits
{
  double uphill{};
  double downhill{};
  double sideways{};
};

// Where the center of mass sits over the support polygon, as distances along the axes of base_link [m] from the
// center of mass to the edges of the polygon's bounding box, and the height of the center of mass above the contacts.
struct TippingGeometry
{
  double behind{};
  double ahead{};
  double right{};
  double left{};
  double height{};

  [[nodiscard]] auto limits() const -> TippingLimits;

  auto operator==(const TippingGeometry&) const -> bool = default;
};

auto tipping_geometry(const Chassis& chassis, std::span<const Eigen::Vector2d> support) -> TippingGeometry;

enum class Tip { backward, forward, sideways };

// Whether the vehicle at rest tips on a plane of `gradient`, heading `yaw`: the line of gravity through the center of
// mass meets the plane outside the support. It is a static check: a turn or a bump tips the vehicle sooner.
auto tips_over(const TippingGeometry& geometry, const SurfaceGradient& gradient, double yaw) -> std::optional<Tip>;

}// namespace control
