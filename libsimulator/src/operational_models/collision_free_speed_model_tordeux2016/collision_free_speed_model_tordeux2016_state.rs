// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{fmt::FmtDouble, kernel::Vector};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CollisionFreeSpeedModelTordeux2016State {
    pub orientation: Vector,
    pub time_gap: f64,
    pub v0: f64,
    pub radius: f64,
}

impl Default for CollisionFreeSpeedModelTordeux2016State {
    fn default() -> Self {
        Self {
            orientation: Vector::ZERO,
            time_gap: 1.0,
            v0: 1.2,
            radius: 0.2,
        }
    }
}

impl Display for CollisionFreeSpeedModelTordeux2016State {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "CollisionFreeSpeedModelTordeux2016[orientation={}, timeGap={}, v0={}, radius={}]",
            self.orientation,
            FmtDouble(self.time_gap),
            FmtDouble(self.v0),
            FmtDouble(self.radius)
        )
    }
}
