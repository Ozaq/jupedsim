// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include "cgal-glue/src/surface.hpp"

#include <rust/cxx.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace jupedsim::cgal_glue
{
/// Splits all faces with more than three corners.
void triangulate_faces(SurfaceBuilder& builder);

/// @param[out] faces the first pair found
/// @return whether there is one
bool first_self_intersection(const Surface& surface, std::array<std::uint32_t, 2>& faces);

/// @param[out] component_of the component of each face
/// @return the number of components
std::size_t connected_components(const Surface& surface, rust::Vec<std::size_t>& component_of);

/// A copy whose faces wind the other way.
std::shared_ptr<Surface> reversed(const Surface& surface);
} // namespace jupedsim::cgal_glue
