// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    any::Any,
    fmt::{self, Debug, Display, Formatter},
    sync::Arc,
};

use crate::error::{Error, Result};

/// What a custom model may keep as the state of an agent. Implemented for every suitable type; its
/// `Display` is how the state shows up in messages.
pub trait CustomState: Any + Display + Send + Sync {}

impl<T: Any + Display + Send + Sync> CustomState for T {}

/// The state of an agent of a custom model: a value of a type only that model knows.
///
/// Cloning it shares the value. Changing the value of one clone leaves the others as they are.
#[derive(Clone)]
pub struct CustomModelState(Arc<dyn CustomState>);

impl CustomModelState {
    pub fn new(value: impl CustomState) -> Self {
        Self(Arc::new(value))
    }

    /// The value. Fails with [`Error::WrongStateType`] if it is not a `T`.
    pub fn get<T: CustomState>(&self) -> Result<&T> {
        let value: &dyn Any = &*self.0;
        value.downcast_ref().ok_or(Error::WrongStateType)
    }

    /// Replaces the value. Fails with [`Error::WrongStateType`] if the old one is not a `T`: the
    /// type of a state never changes.
    pub fn set<T: CustomState>(&mut self, value: T) -> Result<()> {
        self.get::<T>()?;
        *self = Self::new(value);
        Ok(())
    }
}

impl Display for CustomModelState {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        Display::fmt(&*self.0, f)
    }
}

impl Debug for CustomModelState {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(f, "CustomModelState({self})")
    }
}
