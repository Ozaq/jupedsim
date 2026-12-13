// SPDX-License-Identifier: LGPL-3.0-or-later
#include "cgal-glue/src/predicates.hpp"

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>

#include <array>
#include <cstdint>

namespace jupedsim::cgal_glue
{
using Epick = CGAL::Exact_predicates_inexact_constructions_kernel;

std::int32_t orientation(const std::array<double, 6>& coordinates)
{
    const auto& c = coordinates;
    return CGAL::orientation(
        Epick::Point_2{c[0], c[1]}, Epick::Point_2{c[2], c[3]}, Epick::Point_2{c[4], c[5]});
}

bool coplanar(const std::array<double, 12>& coordinates)
{
    const auto& c = coordinates;
    return CGAL::coplanar(
        Epick::Point_3{c[0], c[1], c[2]},
        Epick::Point_3{c[3], c[4], c[5]},
        Epick::Point_3{c[6], c[7], c[8]},
        Epick::Point_3{c[9], c[10], c[11]});
}
} // namespace jupedsim::cgal_glue
