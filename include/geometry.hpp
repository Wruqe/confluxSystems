#pragma once

#include "fleetModel.hpp"

namespace geometry {
[[nodiscard]] constexpr double distanceSquared(Position a, Position b) noexcept {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    return dx * dx + dy * dy;
}
} // namespace geometry
