// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{polygon::Polygon, stage::StageKind};

/// Input area of a stage
#[derive(Clone, Debug, PartialEq)]
pub struct StageArea {
    pub polygon: Polygon,
    pub region_id: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StageDescription {
    pub kind: StageKind,
    pub areas: Vec<StageArea>,
}
