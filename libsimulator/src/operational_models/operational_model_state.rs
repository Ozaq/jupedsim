// SPDX-License-Identifier: LGPL-3.0-or-later
//! The operational models the simulator knows, and the state of an agent of any of them.

use std::fmt::{self, Display, Formatter};

use crate::{
    error::{Error, Result},
    operational_models::{
        AgentState, AnticipationVelocityModelState, CollisionFreeSpeedModelState,
        CollisionFreeSpeedModelTordeux2016State, CustomModelState,
        GeneralizedCentrifugalForceModelState, ModelState, MotivationCollisionFreeSpeedModelState,
        SocialForceModelState, WarpDriverModelState,
    },
};

/// Defines both enums, which have one variant per model, and what there is once per model.
macro_rules! operational_models {
    ($(
        $model:ident($state:ty), printed as $name:literal;
    )*) => {
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub enum OperationalModelType {
            $($model,)*
        }

        impl Display for OperationalModelType {
            fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
                f.write_str(match self {
                    $(Self::$model => $name,)*
                })
            }
        }

        /// What an operational model knows about an agent: the state of one of the models.
        #[derive(Clone, Debug)]
        pub enum OperationalModelState {
            $($model($state),)*
        }

        impl OperationalModelState {
            /// The type of the model this state belongs to.
            pub fn model_type(&self) -> OperationalModelType {
                match self {
                    $(Self::$model(_) => OperationalModelType::$model,)*
                }
            }
        }

        impl Display for OperationalModelState {
            fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
                match self {
                    $(Self::$model(state) => Display::fmt(state, f),)*
                }
            }
        }

        $(
            impl From<$state> for OperationalModelState {
                fn from(state: $state) -> Self {
                    Self::$model(state)
                }
            }

            impl AgentState for $state {
                fn of(state: &OperationalModelState) -> Result<&Self> {
                    match state {
                        OperationalModelState::$model(state) => Ok(state),
                        _ => Err(Error::WrongStateType),
                    }
                }
            }

            impl ModelState for $state {
                const MODEL_TYPE: OperationalModelType = OperationalModelType::$model;

                fn of_mut(state: &mut OperationalModelState) -> Result<&mut Self> {
                    match state {
                        OperationalModelState::$model(state) => Ok(state),
                        _ => Err(Error::WrongStateType),
                    }
                }
            }
        )*
    };
}

// Every model with the state of its agents and the name it has in messages.
operational_models! {
    GeneralizedCentrifugalForce(GeneralizedCentrifugalForceModelState),
        printed as "GeneralizedCentrifugalForceModel";
    CollisionFreeSpeedTordeux2016(CollisionFreeSpeedModelTordeux2016State),
        printed as "CollisionFreeSpeedModelTordeux2016";
    CollisionFreeSpeed(CollisionFreeSpeedModelState), printed as "CollisionFreeSpeedModel";
    MotivationCollisionFreeSpeed(MotivationCollisionFreeSpeedModelState),
        printed as "MotivationCollisionFreeSpeedModel";
    AnticipationVelocityModel(AnticipationVelocityModelState), printed as "AnticipationVelocityModel";
    SocialForce(SocialForceModelState), printed as "SocialForceModel";
    WarpDriver(WarpDriverModelState), printed as "WarpDriverModel";
    CustomModel(CustomModelState), printed as "CustomModel";
}

/// For code that takes the states as they are.
impl AgentState for OperationalModelState {
    fn of(state: &OperationalModelState) -> Result<&Self> {
        Ok(state)
    }
}
