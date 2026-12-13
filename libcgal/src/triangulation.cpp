// SPDX-License-Identifier: LGPL-3.0-or-later
#include "cgal-glue/src/triangulation.hpp"

#include "cgal-glue/src/kernels.hpp"
#include "cgal-glue/src/rings.hpp"
#include "cgal-glue/src/triangulation.rs.h"

#include <CGAL/Constrained_Delaunay_triangulation_2.h>
#include <CGAL/Constrained_triangulation_2.h>
#include <CGAL/Constrained_triangulation_face_base_2.h>
#include <CGAL/Triangulation_data_structure_2.h>
#include <CGAL/Triangulation_vertex_base_2.h>
#include <CGAL/mark_domain_in_triangulation.h>

#include <array>
#include <cstddef>
#include <unordered_map>
#include <vector>

namespace jupedsim::cgal_glue
{
namespace
{
template <class Gt, class Fb = CGAL::Constrained_triangulation_face_base_2<Gt>>
class MyFace : public Fb
{
    bool _in{false};

public:
    using Fb::Fb;
    template <typename TDS2>
    struct Rebind_TDS {
        typedef typename Fb::template Rebind_TDS<TDS2>::Other Fb2;
        typedef MyFace<Gt, Fb2> Other;
    };
    void set_in_domain(bool v) { _in = v; }
    bool get_in_domain() const { return _in; }
};

using Vb = CGAL::Triangulation_vertex_base_2<epick::Kernel>;
using TDS = CGAL::Triangulation_data_structure_2<Vb, MyFace<epick::Kernel>>;
using CDT =
    CGAL::Constrained_Delaunay_triangulation_2<epick::Kernel, TDS, CGAL::Exact_predicates_tag>;
} // namespace

bool triangulate(const Rings& rings, rust::Vec<std::uint32_t>& corners)
{
    CDT cdt{};
    std::unordered_map<CDT::Vertex_handle, std::uint32_t> cdt_vertices{};
    std::uint32_t vertex_id = 0;
    for_each_ring<epick::Kernel>(rings, [&](std::size_t, const epick::Poly& ring) {
        std::vector<CDT::Vertex_handle> handles{};
        handles.reserve(ring.size());
        for(const auto& vertex : ring) {
            const auto handle = cdt.insert(vertex);
            cdt_vertices.emplace(handle, vertex_id++);
            handles.emplace_back(handle);
        }
        for(std::size_t index = 1; index < handles.size(); ++index) {
            cdt.insert_constraint(handles[index - 1], handles[index]);
        }
        cdt.insert_constraint(handles.back(), handles.front()); // close the ring
    });
    CGAL::mark_domain_in_triangulation(cdt);

    for(const auto& face : cdt.finite_face_handles()) {
        if(!face->get_in_domain()) { // Only faces inside the polygon.
            continue;
        }
        for(int corner = 0; corner < 3; ++corner) {
            const auto iter = cdt_vertices.find(face->vertex(corner));
            if(iter == cdt_vertices.end()) {
                // A vertex not in the map got added by triangulation ("Steiner point")
                return false;
            }
            corners.push_back(iter->second);
        }
    }
    return true;
}
} // namespace jupedsim::cgal_glue
