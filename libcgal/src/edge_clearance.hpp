// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <array>

namespace jupedsim::cgal_glue
{
struct Rings;

/// Finds a vertex closer than @p dist to an edge it is not an end point of.
/// @param[out] violation the vertex
/// @return whether there is one
bool find_edge_clearance_violation(
    const Rings& polygon,
    double dist,
    std::array<double, 2>& violation);
} // namespace jupedsim::cgal_glue
