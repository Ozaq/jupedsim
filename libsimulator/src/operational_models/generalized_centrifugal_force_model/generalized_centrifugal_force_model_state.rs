// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{fmt::FmtDouble, kernel::Vector};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeneralizedCentrifugalForceModelState {
    pub orientation: Vector,
    pub speed: f64,
    pub e0: Vector,
    pub orientation_delay: i32,
    pub mass: f64,
    pub tau: f64,
    pub v0: f64,
    pub av: f64,
    pub a_min: f64,
    pub b_min: f64,
    pub b_max: f64,
}

impl Default for GeneralizedCentrifugalForceModelState {
    fn default() -> Self {
        Self {
            orientation: Vector::new(1.0, 0.0),
            speed: 0.0,
            e0: Vector::ZERO,
            orientation_delay: 0,
            mass: 1.0,
            tau: 0.5,
            v0: 1.2,
            av: 1.0,
            a_min: 0.2,
            b_min: 0.2,
            b_max: 0.4,
        }
    }
}

impl Display for GeneralizedCentrifugalForceModelState {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "GCFM[orientation={}, speed={}]",
            self.orientation,
            FmtDouble(self.speed)
        )
    }
}
