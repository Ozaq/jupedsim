// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{kernel::Vector, operational_models::model_state};

model_state! {
    pub struct CollisionFreeSpeedModelTordeux2016State,
        printed as "CollisionFreeSpeedModelTordeux2016" {
        orientation: Vector = Vector::ZERO, printed as "orientation";
        time_gap: f64 = 1.0, printed as "timeGap";
        v0: f64 = 1.2, printed as "v0";
        radius: f64 = 0.2, printed as "radius";
    }
}
