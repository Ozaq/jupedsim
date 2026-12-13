// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <array>
#include <cstdint>

namespace jupedsim::cgal_glue
{
/// CGAL::orientation() of three points.
/// @param coordinates x0, y0, x1, y1, x2, y2
/// @return 1 for a left turn, -1 for a right turn, 0 for collinear points
std::int32_t orientation(const std::array<double, 6>& coordinates);

/// CGAL::coplanar() of four points.
/// @param coordinates x0, y0, z0, x1, ...
bool coplanar(const std::array<double, 12>& coordinates);
} // namespace jupedsim::cgal_glue
