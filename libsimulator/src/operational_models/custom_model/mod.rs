// SPDX-License-Identifier: LGPL-3.0-or-later
//! Operational models implemented outside of the simulator.
//!
//! Such a model implements [`OperationalModel`](super::OperationalModel) like the built-in ones and
//! reports [`OperationalModelType::CustomModel`](super::OperationalModelType::CustomModel). The
//! state of its agents is a [`CustomModelState`] around a type of its own, which it gets back with
//! the typed accessors.

mod custom_model_state;

pub use custom_model_state::{CustomModelState, CustomState};
