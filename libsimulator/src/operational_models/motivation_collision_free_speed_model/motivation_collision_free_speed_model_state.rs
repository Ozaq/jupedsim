// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{kernel::Vector, operational_models::model_state};

model_state! {
    pub struct MotivationCollisionFreeSpeedModelState,
        printed as "MotivationCollisionFreeSpeedModel" {
        orientation: Vector = Vector::new(1.0, 0.0), printed as "orientation";
        strength_neighbor_repulsion: f64 = 8.0, printed as "strengthNeighborRepulsion";
        range_neighbor_repulsion: f64 = 0.1, printed as "rangeNeighborRepulsion";
        strength_geometry_repulsion: f64 = 5.0, printed as "strengthGeometryRepulsion";
        range_geometry_repulsion: f64 = 0.02, printed as "rangeGeometryRepulsion";
        range_x_scale: f64 = 20.0, printed as "rangeXScale";
        range_y_scale: f64 = 8.0, printed as "rangeYScale";
        theta_max_upper_bound: f64 = 1.57, printed as "thetaMaxUpperBound";
        agent_buffer: f64 = 0.0, printed as "agentBuffer";
        time_gap: f64 = 1.0, printed as "timeGap";
        v0: f64 = 1.2, printed as "v0";
        radius: f64 = 0.2, printed as "radius";
        heading_angle: f64 = 0.0, printed as "headingAngle";
    }
}
