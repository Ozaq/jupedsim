// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <rust/cxx.h>

namespace jupedsim::cgal_glue
{
/// CGAL::Polygon_2::is_simple() of the ring.
/// @param coordinates x0, y0, x1, y1, ...
bool is_simple(rust::Slice<const double> coordinates);
} // namespace jupedsim::cgal_glue
