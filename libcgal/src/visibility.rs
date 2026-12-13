// SPDX-License-Identifier: LGPL-3.0-or-later
//! Visibility across the regions of the surface.

use crate::Result;

#[cxx::bridge(namespace = "jupedsim::cgal_glue")]
mod ffi {
    #[derive(Clone, Copy, Debug, PartialEq)]
    struct Segment {
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
    }

    /// An edge between two regions, as seen from one of them.
    #[derive(Clone, Copy, Debug, PartialEq)]
    struct Seam {
        segment: Segment,
        /// The region behind it.
        neighbor: usize,
    }

    /// The walls and seams around a point, region after region.
    ///
    /// Every seam is there twice: in both regions, with the directions reversed.
    #[derive(Clone, Debug, Default, PartialEq)]
    struct Scene {
        walls: Vec<Segment>,
        /// Per region: where its walls end in `walls`. They start where those of the region
        /// before it end.
        wall_ends: Vec<usize>,
        seams: Vec<Seam>,
        /// As `wall_ends`.
        seam_ends: Vec<usize>,
    }

    /// The part of a wall between two parameters, from 0 at its first to 1 at its second point.
    #[derive(Clone, Copy, Debug, PartialEq)]
    struct WallPart {
        /// Index into the walls of the scene.
        wall: usize,
        from: f64,
        to: f64,
    }

    unsafe extern "C++" {
        include!("cgal-glue/src/visibility.hpp");

        fn visible_wall_parts(
            scene: &Scene,
            x: f64,
            y: f64,
            region: usize,
            maximum_distance: f64,
        ) -> Result<Vec<WallPart>>;
    }
}

pub use ffi::{Scene, Seam, Segment, WallPart};

/// The pieces of the walls seen from `point` in `region`, in the order they are found. A piece may
/// reach further than `maximum_distance`, and may come in several parts that touch or overlap.
///
/// The scene has to hold all walls and seams that come as close to `point` as `maximum_distance`.
/// Fails if `point` or `maximum_distance` is not finite.
pub fn visible_wall_parts(
    scene: &Scene,
    point: [f64; 2],
    region: usize,
    maximum_distance: f64,
) -> Result<Vec<WallPart>> {
    let [x, y] = point;
    Ok(ffi::visible_wall_parts(
        scene,
        x,
        y,
        region,
        maximum_distance,
    )?)
}
