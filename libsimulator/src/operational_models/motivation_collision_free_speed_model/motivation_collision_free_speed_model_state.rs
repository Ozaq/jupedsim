// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{fmt::FmtDouble, kernel::Vector};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotivationCollisionFreeSpeedModelState {
    pub orientation: Vector,
    pub strength_neighbor_repulsion: f64,
    pub range_neighbor_repulsion: f64,
    pub strength_geometry_repulsion: f64,
    pub range_geometry_repulsion: f64,
    pub range_x_scale: f64,
    pub range_y_scale: f64,
    pub theta_max_upper_bound: f64,
    pub agent_buffer: f64,
    pub time_gap: f64,
    pub v0: f64,
    pub radius: f64,
    pub heading_angle: f64,
}

impl Default for MotivationCollisionFreeSpeedModelState {
    fn default() -> Self {
        Self {
            orientation: Vector::new(1.0, 0.0),
            strength_neighbor_repulsion: 8.0,
            range_neighbor_repulsion: 0.1,
            strength_geometry_repulsion: 5.0,
            range_geometry_repulsion: 0.02,
            range_x_scale: 20.0,
            range_y_scale: 8.0,
            theta_max_upper_bound: 1.57,
            agent_buffer: 0.0,
            time_gap: 1.0,
            v0: 1.2,
            radius: 0.2,
            heading_angle: 0.0,
        }
    }
}

impl Display for MotivationCollisionFreeSpeedModelState {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "MotivationCollisionFreeSpeedModel[orientation={}, strengthNeighborRepulsion={}, \
             rangeNeighborRepulsion={}, strengthGeometryRepulsion={}, \
             rangeGeometryRepulsion={}, rangeXScale={}, rangeYScale={}, thetaMaxUpperBound={}, \
             agentBuffer={}, timeGap={}, v0={}, radius={}, headingAngle={}]",
            self.orientation,
            FmtDouble(self.strength_neighbor_repulsion),
            FmtDouble(self.range_neighbor_repulsion),
            FmtDouble(self.strength_geometry_repulsion),
            FmtDouble(self.range_geometry_repulsion),
            FmtDouble(self.range_x_scale),
            FmtDouble(self.range_y_scale),
            FmtDouble(self.theta_max_upper_bound),
            FmtDouble(self.agent_buffer),
            FmtDouble(self.time_gap),
            FmtDouble(self.v0),
            FmtDouble(self.radius),
            FmtDouble(self.heading_angle)
        )
    }
}
