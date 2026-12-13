// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{fmt::FmtDouble, kernel::Vector};

/// The defaults come from a joint calibration on the Hermes bottleneck and CrowdQueue gate
/// experiments, see
/// <https://www.jupedsim.org/articles/collision-free-speed-model-defaults.html>.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CollisionFreeSpeedModelState {
    pub orientation: Vector,
    pub strength_neighbor_repulsion: f64,
    pub range_neighbor_repulsion: f64,
    pub strength_geometry_repulsion: f64,
    pub range_geometry_repulsion: f64,
    /// Weight in [0, 1] of the vision factor on neighbor repulsion; 0 is isotropic,
    /// 1 ignores neighbors behind the agent.
    pub neighbor_repulsion_anisotropy: f64,
    pub time_gap: f64,
    pub v0: f64,
    pub radius: f64,
}

impl Default for CollisionFreeSpeedModelState {
    fn default() -> Self {
        Self {
            orientation: Vector::ZERO,
            strength_neighbor_repulsion: 3.34,
            range_neighbor_repulsion: 0.129,
            strength_geometry_repulsion: 5.77,
            range_geometry_repulsion: 0.052,
            neighbor_repulsion_anisotropy: 0.5,
            time_gap: 1.01,
            v0: 1.2,
            radius: 0.119,
        }
    }
}

impl Display for CollisionFreeSpeedModelState {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "CollisionFreeSpeedModel[orientation={}, strengthNeighborRepulsion={}, \
             rangeNeighborRepulsion={}, strengthGeometryRepulsion={}, \
             rangeGeometryRepulsion={}, neighborRepulsionAnisotropy={}, timeGap={}, v0={}, \
             radius={}]",
            self.orientation,
            FmtDouble(self.strength_neighbor_repulsion),
            FmtDouble(self.range_neighbor_repulsion),
            FmtDouble(self.strength_geometry_repulsion),
            FmtDouble(self.range_geometry_repulsion),
            FmtDouble(self.neighbor_repulsion_anisotropy),
            FmtDouble(self.time_gap),
            FmtDouble(self.v0),
            FmtDouble(self.radius)
        )
    }
}
