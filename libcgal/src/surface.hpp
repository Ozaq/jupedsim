// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits_3.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <rust/cxx.h>

#include <cstdint>
#include <memory>

// The Rust side shares a Surface between threads. Only then does CGAL guard what it builds on first
// use with a mutex.
#ifndef CGAL_HAS_THREADS
#error "CGAL is configured without support for threads"
#endif

namespace jupedsim::cgal_glue
{
struct Point3;
struct FaceHit;
struct HalfedgeTables;

using Epick = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<Epick::Point_3>;
using AABBTree =
    CGAL::AABB_tree<CGAL::AABB_traits_3<Epick, CGAL::AABB_face_graph_triangle_primitive<Mesh>>>;

/// Assembles a Surface one face at a time.
class SurfaceBuilder
{
    Mesh _mesh{};

public:
    std::uint32_t add_vertex(Point3 point);
    /// @return Index of the new face, the null index if the face does not fit.
    /// @throws std::out_of_range for an unknown vertex.
    /// @throws std::invalid_argument for less than three vertices.
    std::uint32_t add_face(rust::Slice<const std::uint32_t> vertices);
    Mesh& mesh() { return _mesh; }
};

/// A triangle mesh without removed elements and the AABB tree over its faces. Immutable.
class Surface
{
    Mesh _mesh;
    AABBTree _aabb_tree;

public:
    /// @throws std::invalid_argument if a face is not a triangle.
    explicit Surface(Mesh mesh);
    // The tree refers to the mesh.
    Surface(const Surface& other) = delete;
    Surface& operator=(const Surface& other) = delete;

    const Mesh& mesh() const { return _mesh; }
    const AABBTree& aabb_tree() const { return _aabb_tree; }

    HalfedgeTables halfedge_tables() const;
    bool first_hit_below(Point3 source, FaceHit& hit) const;
    rust::Vec<FaceHit> faces_on_vertical_line(double x, double y) const;
};

std::unique_ptr<SurfaceBuilder> new_surface_builder();
std::shared_ptr<Surface> build(std::unique_ptr<SurfaceBuilder> builder);
} // namespace jupedsim::cgal_glue
