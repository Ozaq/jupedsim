// SPDX-License-Identifier: LGPL-3.0-or-later
//! The state of the agents of one model.

use crate::{
    error::Result,
    operational_models::{OperationalModelState, OperationalModelType},
};

/// Declares the state of the agents of a model: one line per field with its type, its default value
/// and the name it is printed with. This
///
/// ```text
/// model_state! {
///     pub struct WalkerState, printed as "Walker" {
///         velocity: Vector = Vector::ZERO, printed as "velocity";
///         mass: f64 = 80.0, printed as "m";
///         /// Not printed.
///         steps_waited: i32 = 0;
///     }
/// }
/// ```
///
/// declares a struct with the public fields `velocity`, `mass` and `steps_waited`.
/// `WalkerState::default()` has the values after the `=`, and in messages it reads
/// `Walker[velocity=(0, 0), m=80]`.
macro_rules! model_state {
    (
        $(#[$attribute:meta])*
        pub struct $state:ident, printed as $state_name:literal {
            $(
                $(#[$field_attribute:meta])*
                $field:ident: $type:ty = $default:expr $(, printed as $field_name:literal)?;
            )*
        }
    ) => {
        $(#[$attribute])*
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub struct $state {
            $(
                $(#[$field_attribute])*
                pub $field: $type,
            )*
        }

        impl Default for $state {
            fn default() -> Self {
                Self {
                    $($field: $default,)*
                }
            }
        }

        impl std::fmt::Display for $state {
            fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                let fields: Vec<String> = vec![
                    $($(format!("{}={}", $field_name, $crate::fmt::Printed::printed(&self.$field)),)?)*
                ];
                write!(f, "{}[{}]", $state_name, fields.join(", "))
            }
        }
    };
}
pub(super) use model_state;

/// How the state of an agent can be looked at: as the state of one model, see [`ModelState`], or as
/// [`OperationalModelState`] by code that is not about a certain model.
#[diagnostic::on_unimplemented(
    message = "`{Self}` is not the state of a model known to the simulator",
    note = "declare it with `model_state!` and add its model to the table in \
            libsimulator/src/operational_models/operational_model_state.rs"
)]
pub trait AgentState: Clone {
    /// Fails with [`Error::WrongStateType`](crate::Error::WrongStateType) if `state` is the state
    /// of another model.
    fn of(state: &OperationalModelState) -> Result<&Self>;
}

/// The state of the agents of one model.
///
/// Not to be implemented by hand: the table in `operational_model_state.rs` does it for all states
/// listed there.
#[diagnostic::on_unimplemented(
    message = "`{Self}` is not the state of a model known to the simulator",
    note = "declare it with `model_state!` and add its model to the table in \
            libsimulator/src/operational_models/operational_model_state.rs"
)]
pub trait ModelState: AgentState + Into<OperationalModelState> {
    const MODEL_TYPE: OperationalModelType;

    /// [`AgentState::of`], to change the state.
    fn of_mut(state: &mut OperationalModelState) -> Result<&mut Self>;
}
