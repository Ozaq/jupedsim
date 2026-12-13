// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{kernel::Vector, operational_models::model_state};

model_state! {
    /// The defaults come from a joint calibration on the Hermes bottleneck and CrowdQueue gate
    /// experiments, see
    /// <https://www.jupedsim.org/articles/collision-free-speed-model-defaults.html>.
    pub struct CollisionFreeSpeedModelState, printed as "CollisionFreeSpeedModel" {
        orientation: Vector = Vector::ZERO, printed as "orientation";
        strength_neighbor_repulsion: f64 = 3.34, printed as "strengthNeighborRepulsion";
        range_neighbor_repulsion: f64 = 0.129, printed as "rangeNeighborRepulsion";
        strength_geometry_repulsion: f64 = 5.77, printed as "strengthGeometryRepulsion";
        range_geometry_repulsion: f64 = 0.052, printed as "rangeGeometryRepulsion";
        /// Weight in [0, 1] of the vision factor on neighbor repulsion; 0 is isotropic,
        /// 1 ignores neighbors behind the agent.
        neighbor_repulsion_anisotropy: f64 = 0.5, printed as "neighborRepulsionAnisotropy";
        time_gap: f64 = 1.01, printed as "timeGap";
        v0: f64 = 1.2, printed as "v0";
        radius: f64 = 0.119, printed as "radius";
    }
}
