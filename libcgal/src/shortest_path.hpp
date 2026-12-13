// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include "cgal-glue/src/surface.hpp"

#include <CGAL/Surface_mesh_shortest_path.h>
#include <rust/cxx.h>

#include <cstdint>
#include <memory>

namespace jupedsim::cgal_glue
{
struct PathPoint;

/// The shortest paths along a surface to one target.
class ShortestPathTree
{
    using Traits = CGAL::Surface_mesh_shortest_path_traits<Epick, Mesh>;
    using Tree = CGAL::Surface_mesh_shortest_path<Traits>;

    std::shared_ptr<Surface> _surface;
    Tree _tree;

public:
    /// @param target on the surface
    ShortestPathTree(std::shared_ptr<Surface> surface, Point3 target);
    ShortestPathTree(const ShortestPathTree& other) = delete;
    ShortestPathTree& operator=(const ShortestPathTree& other) = delete;

    /// @param source on the surface
    rust::Vec<PathPoint> trace(Point3 source);
    Point3 point_on_halfedge(std::uint32_t halfedge, double t) const;
};

std::unique_ptr<ShortestPathTree>
new_shortest_path_tree(std::shared_ptr<Surface> surface, Point3 target);
} // namespace jupedsim::cgal_glue
