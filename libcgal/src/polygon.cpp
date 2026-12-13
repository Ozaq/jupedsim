// SPDX-License-Identifier: LGPL-3.0-or-later
#include "cgal-glue/src/polygon.hpp"

#include "cgal-glue/src/kernels.hpp"
#include "cgal-glue/src/polygon.rs.h"
#include "cgal-glue/src/rings.hpp"

#include <CGAL/Boolean_set_operations_2.h>
#include <CGAL/Cartesian_converter.h>
#include <CGAL/Gps_segment_traits_2.h>
#include <boost/iterator/function_output_iterator.hpp>
#include <rust/cxx.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>

namespace jupedsim::cgal_glue
{
namespace
{
void fixup_winding(epeck::PolyWithHoles& polygon)
{
    if(polygon.outer_boundary().is_clockwise_oriented()) {
        polygon.outer_boundary().reverse_orientation();
    }
    for(auto& h : polygon.holes()) {
        if(h.is_counterclockwise_oriented())
            h.reverse_orientation();
    }
}

/// Rounds @p ring to doubles, dropping vertices that round onto their predecessor: a cut piece may
/// have vertices closer than a double can tell apart.
epick::Poly to_inexact(const epeck::Poly& ring)
{
    const CGAL::Cartesian_converter<epeck::Kernel, epick::Kernel> convert{};
    epick::Poly inexact{};
    for(auto v = ring.vertices_begin(); v != ring.vertices_end(); ++v) {
        const auto p = convert(*v);
        if(inexact.is_empty() || p != inexact.vertex(inexact.size() - 1)) {
            inexact.push_back(p);
        }
    }
    if(inexact.size() > 1 && inexact.vertex(0) == inexact.vertex(inexact.size() - 1)) {
        inexact.erase(std::prev(inexact.vertices_end()));
    }
    return inexact;
}
} // namespace

bool is_simple(rust::Slice<const double> coordinates)
{
    epick::Poly polygon{};
    polygon.container().reserve(coordinates.size() / 2);
    for(std::size_t i = 0; i + 1 < coordinates.size(); i += 2) {
        polygon.push_back({coordinates[i], coordinates[i + 1]});
    }
    return polygon.is_simple();
}

RingsCheck make_valid(Rings& rings)
{
    auto polygon = as_polygon_with_holes<epeck::Kernel>(rings);
    // Each ring on its own first: orientation, and with it fixup_winding, needs simple rings.
    const auto is_simple_ring = [](const epeck::Poly& ring) {
        return ring.size() >= 3 && ring.is_simple();
    };
    if(!is_simple_ring(polygon.outer_boundary()) ||
       !std::all_of(polygon.holes().begin(), polygon.holes().end(), is_simple_ring)) {
        return RingsCheck::RingNotSimple;
    }
    fixup_winding(polygon);
    // With simple rings, only the holes' placement can make the polygon invalid.
    CGAL::Gps_segment_traits_2<epeck::Kernel> traits;
    if(!CGAL::is_valid_polygon_with_holes(polygon, traits)) {
        return RingsCheck::HolesMisplaced;
    }
    rings.coordinates.clear();
    rings.sizes.clear();
    append_ring(rings, polygon.outer_boundary());
    for(const auto& hole : polygon.holes()) {
        append_ring(rings, hole);
    }
    return RingsCheck::Valid;
}

std::int32_t oriented_side(const Rings& a, const Rings& b)
{
    return CGAL::oriented_side(
        as_polygon_with_holes<epeck::Kernel>(a), as_polygon_with_holes<epeck::Kernel>(b));
}

Rings clip(const Rings& polygon, const Rings& area)
{
    Rings pieces{};
    CGAL::intersection(
        as_polygon_with_holes<epeck::Kernel>(polygon),
        as_polygon_with_holes<epeck::Kernel>(area).outer_boundary(),
        boost::make_function_output_iterator([&pieces](const epeck::PolyWithHoles& piece) {
            append_ring(pieces, to_inexact(piece.outer_boundary()));
        }));
    return pieces;
}
} // namespace jupedsim::cgal_glue
