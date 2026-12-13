// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <rust/cxx.h>

#include <cstddef>

namespace jupedsim::cgal_glue
{
struct Scene;
struct WallPart;

/// Finds the pieces of the walls seen from (@p x, @p y) in @p region.
rust::Vec<WallPart> visible_wall_parts(
    const Scene& scene,
    double x,
    double y,
    std::size_t region,
    double maximum_distance);
} // namespace jupedsim::cgal_glue
