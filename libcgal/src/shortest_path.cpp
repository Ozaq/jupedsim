// SPDX-License-Identifier: LGPL-3.0-or-later
#include "cgal-glue/src/shortest_path.hpp"

#include "cgal-glue/src/shortest_path.rs.h"
#include "cgal-glue/src/surface.hpp"
#include "cgal-glue/src/surface.rs.h"

#include <rust/cxx.h>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <utility>

namespace jupedsim::cgal_glue
{
namespace
{
Point3 as_point(const Epick::Point_3& p)
{
    return {p.x(), p.y(), p.z()};
}
} // namespace

ShortestPathTree::ShortestPathTree(std::shared_ptr<Surface> surface, Point3 target)
    : _surface(std::move(surface)), _tree(_surface->mesh())
{
    const auto to_loc =
        _tree.locate(Epick::Point_3{target.x, target.y, target.z}, _surface->aabb_tree());
    _tree.add_source_point(to_loc);
    _tree.build_sequence_tree();
}

rust::Vec<PathPoint> ShortestPathTree::trace(Point3 source)
{
    const auto from_loc =
        _tree.locate(Epick::Point_3{source.x, source.y, source.z}, _surface->aabb_tree());

    // The very points `shortest_path_points_to_source_points` gives -- that call is this walk
    // with the kind of simplex thrown away.
    struct Collector {
        Tree& tree;
        rust::Vec<PathPoint> path{};

        void operator()(Mesh::Halfedge_index e, Epick::FT t)
        {
            path.push_back({Simplex::Halfedge, e.idx(), t, as_point(tree.point(e, t))});
        }
        void operator()(Mesh::Vertex_index v)
        {
            path.push_back({Simplex::Vertex, v.idx(), 0.0, as_point(tree.point(v))});
        }
        void operator()(Mesh::Face_index f, const Tree::Barycentric_coordinates& bc)
        {
            path.push_back({Simplex::Face, f.idx(), 0.0, as_point(tree.point(f, bc))});
        }
    };
    Collector collector{_tree};
    _tree.shortest_path_sequence_to_source_points(from_loc.first, from_loc.second, collector);
    return std::move(collector.path);
}

Point3 ShortestPathTree::point_on_halfedge(std::uint32_t halfedge, double t) const
{
    if(halfedge >= _surface->mesh().number_of_halfedges()) {
        throw std::out_of_range("Unknown halfedge.");
    }
    return as_point(_tree.point(Mesh::Halfedge_index{halfedge}, t));
}

std::unique_ptr<ShortestPathTree>
new_shortest_path_tree(std::shared_ptr<Surface> surface, Point3 target)
{
    return std::make_unique<ShortestPathTree>(std::move(surface), target);
}
} // namespace jupedsim::cgal_glue
