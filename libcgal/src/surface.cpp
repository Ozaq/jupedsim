// SPDX-License-Identifier: LGPL-3.0-or-later
#include "cgal-glue/src/surface.hpp"

#include "cgal-glue/src/surface.rs.h"

#include <CGAL/boost/graph/helpers.h>
#include <rust/cxx.h>

#include <cstdint>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace jupedsim::cgal_glue
{
namespace
{
Point3 as_point(const Epick::Point_3& p)
{
    return {p.x(), p.y(), p.z()};
}

/// A vertical line meets a walkable face in a point. The intersection is a segment only if the
/// face is vertical.
template <typename Intersection>
FaceHit as_face_hit(const Intersection& hit)
{
    const auto* point = std::get_if<Epick::Point_3>(&hit.first);
    if(!point) {
        throw std::logic_error("Vertical face hit by a vertical line.");
    }
    return {hit.second.idx(), as_point(*point)};
}
} // namespace

std::uint32_t SurfaceBuilder::add_vertex(Point3 point)
{
    return _mesh.add_vertex(Epick::Point_3{point.x, point.y, point.z}).idx();
}

std::uint32_t SurfaceBuilder::add_face(rust::Slice<const std::uint32_t> vertices)
{
    if(vertices.size() < 3) {
        throw std::invalid_argument("A face needs at least 3 vertices.");
    }
    std::vector<Mesh::Vertex_index> corners{};
    corners.reserve(vertices.size());
    for(const auto v : vertices) {
        if(v >= _mesh.number_of_vertices()) {
            throw std::out_of_range("Unknown vertex of a face.");
        }
        corners.emplace_back(v);
    }
    return _mesh.add_face(corners).idx();
}

Surface::Surface(Mesh mesh) : _mesh(std::move(mesh))
{
    // Compact indices: the tables run through all elements.
    _mesh.collect_garbage();
    // The halfedge tables and the tree rely on it.
    if(!CGAL::is_triangle_mesh(_mesh)) {
        throw std::invalid_argument("The mesh has faces that are not triangles.");
    }
    _aabb_tree.insert(_mesh.faces().begin(), _mesh.faces().end(), _mesh);
    // Not on the first query, which may come from several threads.
    _aabb_tree.build();
}

HalfedgeTables Surface::halfedge_tables() const
{
    HalfedgeTables tables{};
    tables.points.reserve(_mesh.number_of_vertices());
    tables.vertex_halfedge.reserve(_mesh.number_of_vertices());
    for(const auto v : _mesh.vertices()) {
        tables.points.push_back(as_point(_mesh.point(v)));
        tables.vertex_halfedge.push_back(_mesh.halfedge(v).idx());
    }
    tables.halfedge_target.reserve(_mesh.number_of_halfedges());
    tables.halfedge_next.reserve(_mesh.number_of_halfedges());
    tables.halfedge_prev.reserve(_mesh.number_of_halfedges());
    tables.halfedge_face.reserve(_mesh.number_of_halfedges());
    for(const auto h : _mesh.halfedges()) {
        tables.halfedge_target.push_back(_mesh.target(h).idx());
        tables.halfedge_next.push_back(_mesh.next(h).idx());
        tables.halfedge_prev.push_back(_mesh.prev(h).idx());
        tables.halfedge_face.push_back(_mesh.face(h).idx());
    }
    tables.face_halfedge.reserve(_mesh.number_of_faces());
    for(const auto f : _mesh.faces()) {
        tables.face_halfedge.push_back(_mesh.halfedge(f).idx());
    }
    return tables;
}

bool Surface::first_hit_below(Point3 source, FaceHit& hit) const
{
    const Epick::Ray_3 ray(
        Epick::Point_3{source.x, source.y, source.z}, Epick::Direction_3(0, 0, -1));
    const auto first = _aabb_tree.first_intersection(ray);
    if(!first) {
        return false;
    }
    hit = as_face_hit(*first);
    return true;
}

rust::Vec<FaceHit> Surface::faces_on_vertical_line(double x, double y) const
{
    const Epick::Line_3 vertical(Epick::Point_3{x, y, 0}, Epick::Direction_3(0, 0, 1));
    std::vector<AABBTree::Intersection_and_primitive_id<Epick::Line_3>::Type> hits{};
    _aabb_tree.all_intersections(vertical, std::back_inserter(hits));

    rust::Vec<FaceHit> faces{};
    faces.reserve(hits.size());
    for(const auto& hit : hits) {
        faces.push_back(as_face_hit(hit));
    }
    return faces;
}

std::unique_ptr<SurfaceBuilder> new_surface_builder()
{
    return std::make_unique<SurfaceBuilder>();
}

std::shared_ptr<Surface> build(std::unique_ptr<SurfaceBuilder> builder)
{
    return std::make_shared<Surface>(std::move(builder->mesh()));
}
} // namespace jupedsim::cgal_glue
