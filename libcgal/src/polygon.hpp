// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <rust/cxx.h>

#include <cstdint>

namespace jupedsim::cgal_glue
{
struct Rings;
enum class RingsCheck : std::uint8_t;

/// CGAL::Polygon_2::is_simple() of the ring.
/// @param coordinates x0, y0, x1, y1, ...
bool is_simple(rust::Slice<const double> coordinates);

/// Checks a polygon with holes. If it is valid, its rings get the winding CGAL expects.
RingsCheck make_valid(Rings& rings);

/// CGAL::oriented_side() of two valid polygons with holes: 1 if their interiors overlap, 0 if only
/// their boundaries touch, else -1.
std::int32_t oriented_side(const Rings& a, const Rings& b);

/// The outer boundaries of the intersection of a valid polygon with holes and a simple
/// counterclockwise ring, rounded to doubles.
Rings clip(const Rings& polygon, const Rings& area);
} // namespace jupedsim::cgal_glue
