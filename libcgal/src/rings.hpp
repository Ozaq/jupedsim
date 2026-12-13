// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include "cgal-glue/src/polygon.rs.h"

#include <CGAL/Polygon_2.h>
#include <CGAL/Polygon_with_holes_2.h>
#include <CGAL/number_utils.h>

#include <cstddef>

namespace jupedsim::cgal_glue
{
/// Calls @p visit with the index and the CGAL polygon of every ring in @p rings.
template <typename Kernel, typename Visitor>
void for_each_ring(const Rings& rings, Visitor&& visit)
{
    std::size_t first = 0;
    for(std::size_t index = 0; index < rings.sizes.size(); ++index) {
        const std::size_t last = first + rings.sizes[index];
        CGAL::Polygon_2<Kernel> ring{};
        ring.container().reserve(last - first);
        for(std::size_t i = first; i < last; ++i) {
            ring.push_back({rings.coordinates.at(2 * i), rings.coordinates.at(2 * i + 1)});
        }
        visit(index, ring);
        first = last;
    }
}

/// The first ring is the outer boundary, the others are holes. They are copied verbatim.
template <typename Kernel>
CGAL::Polygon_with_holes_2<Kernel> as_polygon_with_holes(const Rings& rings)
{
    CGAL::Polygon_with_holes_2<Kernel> polygon{};
    for_each_ring<Kernel>(rings, [&polygon](std::size_t index, const auto& ring) {
        if(index == 0) {
            polygon.outer_boundary() = ring;
        } else {
            polygon.add_hole(ring);
        }
    });
    return polygon;
}

template <typename Kernel>
void append_ring(Rings& rings, const CGAL::Polygon_2<Kernel>& ring)
{
    for(const auto& p : ring) {
        rings.coordinates.push_back(CGAL::to_double(p.x()));
        rings.coordinates.push_back(CGAL::to_double(p.y()));
    }
    rings.sizes.push_back(ring.size());
}
} // namespace jupedsim::cgal_glue
