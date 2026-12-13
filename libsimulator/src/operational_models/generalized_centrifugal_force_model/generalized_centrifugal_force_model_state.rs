// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{kernel::Vector, operational_models::model_state};

model_state! {
    pub struct GeneralizedCentrifugalForceModelState, printed as "GCFM" {
        orientation: Vector = Vector::new(1.0, 0.0), printed as "orientation";
        speed: f64 = 0.0, printed as "speed";
        e0: Vector = Vector::ZERO;
        orientation_delay: i32 = 0;
        mass: f64 = 1.0;
        tau: f64 = 0.5;
        v0: f64 = 1.2;
        av: f64 = 1.0;
        a_min: f64 = 0.2;
        b_min: f64 = 0.2;
        b_max: f64 = 0.4;
    }
}
