// SPDX-License-Identifier: LGPL-3.0-or-later
#include "cgal-glue/src/polygon.hpp"

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_2.h>

#include <cstddef>

namespace jupedsim::cgal_glue
{
namespace
{
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Poly = CGAL::Polygon_2<Kernel>;

Poly as_polygon(rust::Slice<const double> coordinates)
{
    Poly polygon{};
    polygon.container().reserve(coordinates.size() / 2);
    for(std::size_t i = 0; i + 1 < coordinates.size(); i += 2) {
        polygon.push_back({coordinates[i], coordinates[i + 1]});
    }
    return polygon;
}
} // namespace

bool is_simple(rust::Slice<const double> coordinates)
{
    return as_polygon(coordinates).is_simple();
}
} // namespace jupedsim::cgal_glue
