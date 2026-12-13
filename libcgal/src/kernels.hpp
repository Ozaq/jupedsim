// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <CGAL/Exact_predicates_exact_constructions_kernel.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_2.h>
#include <CGAL/Polygon_with_holes_2.h>

namespace jupedsim::cgal_glue
{
/// Exact predicates, constructed points are rounded.
namespace epick
{
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point2D = Kernel::Point_2;
using Segment2D = Kernel::Segment_2;
using Poly = CGAL::Polygon_2<Kernel>;
using PolyWithHoles = CGAL::Polygon_with_holes_2<Kernel>;
} // namespace epick

/// Constructed points are exact too.
namespace epeck
{
using Kernel = CGAL::Exact_predicates_exact_constructions_kernel;
using Point2D = Kernel::Point_2;
using Segment2D = Kernel::Segment_2;
using Line2D = Kernel::Line_2;
using Poly = CGAL::Polygon_2<Kernel>;
using PolyWithHoles = CGAL::Polygon_with_holes_2<Kernel>;
} // namespace epeck
} // namespace jupedsim::cgal_glue
