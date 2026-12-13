// SPDX-License-Identifier: LGPL-3.0-or-later
//! Algorithms on the surface as a whole, for checking and repairing it.

use cxx::SharedPtr;

use crate::{Result, Surface, SurfaceBuilder};

#[cxx::bridge(namespace = "jupedsim::cgal_glue")]
mod ffi {
    unsafe extern "C++" {
        include!("cgal-glue/src/mesh_processing.hpp");

        type SurfaceBuilder = crate::surface::ffi::SurfaceBuilder;
        type Surface = crate::surface::ffi::Surface;

        fn triangulate_faces(builder: Pin<&mut SurfaceBuilder>) -> Result<()>;
        fn first_self_intersection(surface: &Surface, faces: &mut [u32; 2]) -> Result<bool>;
        fn connected_components(surface: &Surface, component_of: &mut Vec<usize>) -> Result<usize>;
        fn reversed(surface: &Surface) -> Result<SharedPtr<Surface>>;
    }
}

/// The connected components of a surface.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Components {
    pub count: usize,
    /// Per face.
    pub component_of: Vec<usize>,
}

/// Splits all faces with more than three corners into triangles.
pub fn triangulate_faces(builder: &mut SurfaceBuilder) -> Result<()> {
    Ok(ffi::triangulate_faces(builder.0.pin_mut())?)
}

/// The first pair of faces found that have more in common than the vertices and edges they share.
pub fn first_self_intersection(surface: &Surface) -> Result<Option<[u32; 2]>> {
    let mut faces = [0; 2];
    let found = ffi::first_self_intersection(&surface.0, &mut faces)?;
    Ok(found.then_some(faces))
}

/// Which faces hang together over common edges.
pub fn connected_components(surface: &Surface) -> Result<Components> {
    let mut component_of = Vec::new();
    let count = ffi::connected_components(&surface.0, &mut component_of)?;
    Ok(Components {
        count,
        component_of,
    })
}

/// The same surface with all faces winding the other way.
pub fn reversed(surface: &Surface) -> Result<Surface> {
    let reversed: SharedPtr<_> = ffi::reversed(&surface.0)?;
    Ok(Surface(reversed))
}
