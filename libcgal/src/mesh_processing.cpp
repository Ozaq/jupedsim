// SPDX-License-Identifier: LGPL-3.0-or-later
#include "cgal-glue/src/mesh_processing.hpp"

#include "cgal-glue/src/surface.hpp"

#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <CGAL/Polygon_mesh_processing/triangulate_faces.h>
#include <CGAL/boost/graph/helpers.h>
#include <boost/property_map/property_map.hpp>
#include <rust/cxx.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <utility>
#include <vector>

namespace jupedsim::cgal_glue
{
namespace pmp = CGAL::Polygon_mesh_processing;

void triangulate_faces(SurfaceBuilder& builder)
{
    if(!CGAL::is_triangle_mesh(builder.mesh())) {
        pmp::triangulate_faces(builder.mesh());
    }
}

bool first_self_intersection(const Surface& surface, std::array<std::uint32_t, 2>& faces)
{
    std::vector<std::pair<Mesh::Face_index, Mesh::Face_index>> intersecting{};
    pmp::self_intersections(surface.mesh(), std::back_inserter(intersecting));
    if(intersecting.empty()) {
        return false;
    }
    faces = {intersecting.front().first.idx(), intersecting.front().second.idx()};
    return true;
}

std::size_t connected_components(const Surface& surface, rust::Vec<std::size_t>& component_of)
{
    const auto& mesh = surface.mesh();
    std::vector<std::size_t> component(mesh.number_of_faces(), 0);
    const auto count = pmp::connected_components(
        mesh,
        boost::make_iterator_property_map(std::begin(component), get(CGAL::face_index, mesh)));
    component_of.reserve(component.size());
    for(const auto c : component) {
        component_of.push_back(c);
    }
    return count;
}

std::shared_ptr<Surface> reversed(const Surface& surface)
{
    Mesh mesh = surface.mesh();
    pmp::reverse_face_orientations(mesh);
    return std::make_shared<Surface>(std::move(mesh));
}
} // namespace jupedsim::cgal_glue
