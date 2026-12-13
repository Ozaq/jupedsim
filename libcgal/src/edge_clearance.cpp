// SPDX-License-Identifier: LGPL-3.0-or-later
#include "cgal-glue/src/edge_clearance.hpp"

#include "cgal-glue/src/edge_clearance.rs.h"
#include "cgal-glue/src/kernels.hpp"
#include "cgal-glue/src/rings.hpp"

#include <CGAL/Bbox_2.h>
#include <CGAL/Box_intersection_d/Box_with_info_d.h>
#include <CGAL/box_intersection_d.h>

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

namespace jupedsim::cgal_glue
{
bool find_edge_clearance_violation(
    const Rings& polygon,
    double dist,
    std::array<double, 2>& violation_out)
{
    // Each vertex gets a box around its point, each edge its axis-aligned bounding box (AABB)
    // grown by dist. CGAL's box_intersection_d finds the overlapping pairs: the vertices that may
    // be too close to an edge. For these, the exact distance decides.
    std::vector<epick::Point2D> points{};
    std::vector<std::array<std::size_t, 2>> edges{};
    for_each_ring<epick::Kernel>(polygon, [&points, &edges](std::size_t, const epick::Poly& ring) {
        const std::size_t first = points.size();
        for(std::size_t index = 0; index < ring.size(); ++index) {
            points.push_back(ring.vertex(index));
            edges.push_back({first + index, first + (index + 1) % ring.size()});
        }
    });

    using Box = CGAL::Box_intersection_d::Box_with_info_d<double, 2, std::size_t>;
    std::vector<Box> vertex_boxes{};
    vertex_boxes.reserve(points.size());
    for(std::size_t index = 0; index < points.size(); ++index) {
        vertex_boxes.emplace_back(points[index].bbox(), index);
    }
    std::vector<Box> edge_boxes{};
    edge_boxes.reserve(edges.size());
    for(std::size_t index = 0; index < edges.size(); ++index) {
        const CGAL::Bbox_2 box = points[edges[index][0]].bbox() + points[edges[index][1]].bbox();
        edge_boxes.emplace_back(
            CGAL::Bbox_2(
                box.xmin() - dist, box.ymin() - dist, box.xmax() + dist, box.ymax() + dist),
            index);
    }

    const double dist_sq = dist * dist;
    std::optional<epick::Point2D> violation{};
    CGAL::box_intersection_d(
        vertex_boxes.begin(),
        vertex_boxes.end(),
        edge_boxes.begin(),
        edge_boxes.end(),
        [&](const Box& vertex_box, const Box& edge_box) {
            const std::size_t vertex = vertex_box.info();
            const auto [source, target] = edges[edge_box.info()];
            if(violation || vertex == source || vertex == target) {
                return;
            }
            const epick::Segment2D edge{points[source], points[target]};
            if(CGAL::squared_distance(points[vertex], edge) < dist_sq) {
                violation = points[vertex];
            }
        });
    if(violation) {
        violation_out = {violation->x(), violation->y()};
    }
    return violation.has_value();
}
} // namespace jupedsim::cgal_glue
