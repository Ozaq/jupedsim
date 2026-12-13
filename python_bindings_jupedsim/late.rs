// SPDX-License-Identifier: LGPL-3.0-or-later

use atomic_refcell::AtomicRefCell;
use pyo3::{exceptions::PyTypeError, prelude::*};

use crate::errors::simulation_error;

/// What a Python object holds from its `__init__` on.
///
/// The classes that users derive from take their arguments in `__init__`, not in `__new__`: a
/// derived class may have an `__init__` with other parameters, which calls this one. Until then
/// there is nothing to work with, and every method raises.
///
/// No method of this type ever blocks. A value that is in use cannot be changed; that takes a
/// callback that gets back to the object whose method called it.
pub struct Late<T> {
    class: &'static str,
    value: AtomicRefCell<Option<T>>,
}

impl<T> Late<T> {
    /// For `__new__` of `class`.
    pub fn empty(class: &'static str) -> Self {
        Self {
            class,
            value: AtomicRefCell::new(None),
        }
    }

    /// For objects that are not created by Python.
    pub fn of(class: &'static str, value: T) -> Self {
        Self {
            class,
            value: AtomicRefCell::new(Some(value)),
        }
    }

    /// For `__init__`.
    pub fn set(&self, value: T) -> PyResult<()> {
        let mut slot = self.value.try_borrow_mut().map_err(|_| self.in_use())?;
        let previous = slot.replace(value);
        // Dropping it may run Python code.
        drop(slot);
        drop(previous);
        Ok(())
    }

    pub fn read<R>(&self, f: impl FnOnce(&T) -> PyResult<R>) -> PyResult<R> {
        let slot = self.value.try_borrow().map_err(|_| self.in_use())?;
        f(slot.as_ref().ok_or_else(|| self.missing())?)
    }

    pub fn write<R>(&self, f: impl FnOnce(&mut T) -> PyResult<R>) -> PyResult<R> {
        let mut slot = self.value.try_borrow_mut().map_err(|_| self.in_use())?;
        f(slot.as_mut().ok_or_else(|| self.missing())?)
    }

    fn in_use(&self) -> PyErr {
        simulation_error(format!(
            "This {} is in use by a call that has not returned yet.",
            self.class
        ))
    }

    fn missing(&self) -> PyErr {
        PyTypeError::new_err(format!(
            "jupedsim.pyjupedsim.{}.__init__() must be called when overriding __init__",
            self.class
        ))
    }
}
