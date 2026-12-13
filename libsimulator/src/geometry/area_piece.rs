// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{geometry::RegionId, polygon::Ring};

/// A piece of a polygon that lies in one region. The polygon is clipped to the region's footprint,
/// and only the outer boundary is taken (holes are ignored).
#[derive(Clone, Debug, PartialEq)]
pub struct AreaPiece {
    pub polygon: Ring,
    pub region_id: RegionId,
}
