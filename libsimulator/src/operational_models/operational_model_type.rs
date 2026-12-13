// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum OperationalModelType {
    CollisionFreeSpeedTordeux2016,
    GeneralizedCentrifugalForce,
    CollisionFreeSpeed,
    MotivationCollisionFreeSpeed,
    AnticipationVelocityModel,
    SocialForce,
    WarpDriver,
    CustomModel,
}

impl Display for OperationalModelType {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::CollisionFreeSpeedTordeux2016 => "CollisionFreeSpeedModelTordeux2016",
            Self::GeneralizedCentrifugalForce => "GeneralizedCentrifugalForceModel",
            Self::CollisionFreeSpeed => "CollisionFreeSpeedModel",
            Self::MotivationCollisionFreeSpeed => "MotivationCollisionFreeSpeedModel",
            Self::AnticipationVelocityModel => "AnticipationVelocityModel",
            Self::SocialForce => "SocialForceModel",
            Self::WarpDriver => "WarpDriverModel",
            Self::CustomModel => "CustomModel",
        })
    }
}
