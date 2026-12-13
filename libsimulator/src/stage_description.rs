// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{geometry::RegionId, polygon::Polygon, stage::StageKind};

/// Input area of a stage
#[derive(Clone, Debug, PartialEq)]
pub struct StageArea {
    pub polygon: Polygon,
    pub region_id: RegionId,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StageDescription {
    pub kind: StageKind,
    pub areas: Vec<StageArea>,
}
