// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <rust/cxx.h>

#include <cstdint>

namespace jupedsim::cgal_glue
{
struct Rings;

/// Constrained Delaunay triangulation of a polygon with holes.
/// @param[out] corners three per triangle, as indices into the points of @p rings
/// @return false if the rings intersect each other
bool triangulate(const Rings& rings, rust::Vec<std::uint32_t>& corners);
} // namespace jupedsim::cgal_glue
