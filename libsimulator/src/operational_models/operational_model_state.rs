// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{
    error::{Error, Result},
    operational_models::{
        AnticipationVelocityModelState, CollisionFreeSpeedModelState,
        CollisionFreeSpeedModelTordeux2016State, CustomModelState,
        GeneralizedCentrifugalForceModelState, MotivationCollisionFreeSpeedModelState,
        OperationalModelType, SocialForceModelState, WarpDriverModelState,
    },
};

/// Defines the enum with one variant per model, and what exists once per variant: the accessors,
/// the conversion from the state, its type and how it is displayed.
macro_rules! operational_model_state {
    ($($variant:ident($state:ty), $model_type:ident, $get:ident, $get_mut:ident;)*) => {
        /// What an operational model knows about an agent.
        #[derive(Clone, Debug)]
        pub enum OperationalModelState {
            $($variant($state),)*
        }

        impl OperationalModelState {
            /// The type of the model this state belongs to.
            pub fn model_type(&self) -> OperationalModelType {
                match self {
                    $(Self::$variant(_) => OperationalModelType::$model_type,)*
                }
            }

            $(
                /// Fails with [`Error::WrongStateType`] if this is the state of another model.
                pub fn $get(&self) -> Result<&$state> {
                    match self {
                        Self::$variant(state) => Ok(state),
                        _ => Err(Error::WrongStateType),
                    }
                }

                /// Fails with [`Error::WrongStateType`] if this is the state of another model.
                pub fn $get_mut(&mut self) -> Result<&mut $state> {
                    match self {
                        Self::$variant(state) => Ok(state),
                        _ => Err(Error::WrongStateType),
                    }
                }
            )*
        }

        $(
            impl From<$state> for OperationalModelState {
                fn from(state: $state) -> Self {
                    Self::$variant(state)
                }
            }
        )*

        impl Display for OperationalModelState {
            fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
                match self {
                    $(Self::$variant(state) => Display::fmt(state, f),)*
                }
            }
        }
    };
}

operational_model_state! {
    GeneralizedCentrifugalForce(GeneralizedCentrifugalForceModelState),
        GeneralizedCentrifugalForce,
        generalized_centrifugal_force, generalized_centrifugal_force_mut;
    CollisionFreeSpeedTordeux2016(CollisionFreeSpeedModelTordeux2016State),
        CollisionFreeSpeedTordeux2016,
        collision_free_speed_tordeux2016, collision_free_speed_tordeux2016_mut;
    CollisionFreeSpeed(CollisionFreeSpeedModelState),
        CollisionFreeSpeed,
        collision_free_speed, collision_free_speed_mut;
    MotivationCollisionFreeSpeed(MotivationCollisionFreeSpeedModelState),
        MotivationCollisionFreeSpeed,
        motivation_collision_free_speed, motivation_collision_free_speed_mut;
    AnticipationVelocity(AnticipationVelocityModelState),
        AnticipationVelocityModel,
        anticipation_velocity, anticipation_velocity_mut;
    SocialForce(SocialForceModelState),
        SocialForce,
        social_force, social_force_mut;
    WarpDriver(WarpDriverModelState),
        WarpDriver,
        warp_driver, warp_driver_mut;
    Custom(CustomModelState),
        CustomModel,
        custom, custom_mut;
}
