// SPDX-License-Identifier: LGPL-3.0-or-later
//! The exceptions of the module, and how the errors of the simulator become exceptions.

use std::panic::{AssertUnwindSafe, catch_unwind};

use pyo3::{
    exceptions::{
        PyException, PyKeyError, PyMemoryError, PyRuntimeError, PyTypeError, PyValueError,
    },
    intern,
    prelude::*,
    sync::PyOnceLock,
    types::{IntoPyDict, PyTuple, PyType},
};
use simulator::Error;

struct Exceptions {
    simulation_error: Py<PyType>,
    not_found_error: Py<PyType>,
    invalid_value_error: Py<PyType>,
    invalid_type_error: Py<PyType>,
    internal_error: Py<PyType>,
}

static EXCEPTIONS: PyOnceLock<Exceptions> = PyOnceLock::new();

fn new_exception<'py>(
    name: &str,
    doc: &str,
    bases: impl IntoPyObject<'py, Target = PyTuple, Error = PyErr>,
    py: Python<'py>,
) -> PyResult<Bound<'py, PyType>> {
    let members = [("__module__", "jupedsim.pyjupedsim"), ("__doc__", doc)];
    let new = (name, bases, members.into_py_dict(py)?);
    Ok(py.get_type::<PyType>().call1(new)?.cast_into()?)
}

fn exceptions(py: Python<'_>) -> PyResult<&Exceptions> {
    EXCEPTIONS.get_or_try_init(py, || {
        let simulation_error = new_exception(
            "SimulationError",
            "Raised for simulation errors, e.g. when accessing an agent handle whose\n\
             agent no longer exists or when calling mutating simulation methods from a\n\
             custom-model callback.",
            (py.get_type::<PyException>(),),
            py,
        )?;
        let not_found_error = new_exception(
            "NotFoundError",
            "Raised when an id refers to nothing, e.g. an unknown region or agent id.\n\
             It is both a :class:`SimulationError` and a :class:`KeyError`.",
            (&simulation_error, py.get_type::<PyKeyError>()),
            py,
        )?;
        // A KeyError takes its message as the key and would put it in quotes.
        let name = intern!(py, "__str__");
        not_found_error.setattr(name, py.get_type::<PyException>().getattr(name)?)?;
        let invalid_value_error = new_exception(
            "InvalidValueError",
            "Raised when a value is not allowed, e.g. an invalid polygon or a model\n\
             parameter out of range. It is both a :class:`SimulationError` and a\n\
             :class:`ValueError`.",
            (&simulation_error, py.get_type::<PyValueError>()),
            py,
        )?;
        let invalid_type_error = new_exception(
            "InvalidTypeError",
            "Raised when an object has the wrong type, e.g. a state that belongs to\n\
             another model. It is both a :class:`SimulationError` and a\n\
             :class:`TypeError`.",
            (&simulation_error, py.get_type::<PyTypeError>()),
            py,
        )?;
        let internal_error = new_exception(
            "JupedsimInternalError",
            "Raised when a check fails that should never fail. This is a bug in\n\
             JuPedSim, please report it.",
            (py.get_type::<PyRuntimeError>(),),
            py,
        )?;
        Ok(Exceptions {
            simulation_error: simulation_error.unbind(),
            not_found_error: not_found_error.unbind(),
            invalid_value_error: invalid_value_error.unbind(),
            invalid_type_error: invalid_type_error.unbind(),
            internal_error: internal_error.unbind(),
        })
    })
}

/// The exception that tells the user about `error`. What a model or a callback written in Python
/// raised comes out as the same exception object again, with its traceback.
pub fn to_exception(error: Error) -> PyErr {
    let message = error.to_string();
    Python::attach(|py| {
        let types = match exceptions(py) {
            Ok(types) => types,
            Err(error) => return error,
        };
        let exception = match error {
            Error::Simulation(_) => &types.simulation_error,
            Error::NotFound(_) => &types.not_found_error,
            Error::InvalidValue(_) => &types.invalid_value_error,
            Error::InvalidType(_) => &types.invalid_type_error,
            Error::Internal(_) => &types.internal_error,
            Error::OutOfMemory(_) => return PyMemoryError::new_err(message),
            Error::WrongStateType => return PyRuntimeError::new_err(message),
            Error::External(error) => {
                return match error.downcast::<PyErr>() {
                    Ok(raised) => *raised,
                    Err(_) => PyRuntimeError::new_err(message),
                };
            }
        };
        PyErr::from_type(exception.bind(py).clone(), (message,))
    })
}

/// Hands an exception through the simulator. [`to_exception`] unpacks it.
pub fn from_exception(exception: PyErr) -> Error {
    Error::External(Box::new(exception))
}

/// Calls the simulator. Every call that can fail goes through here, or through
/// [`SharedSimulation`](crate::shared_simulation::SharedSimulation), so that neither its errors nor a
/// panic, which would be a bug, reach the user as anything but the documented exceptions.
pub fn call<T>(simulator: impl FnOnce() -> simulator::Result<T>) -> PyResult<T> {
    catch(simulator).map_err(to_exception)
}

/// Like [`call`], and lets other threads of Python run meanwhile.
pub fn call_detached<T: Send>(
    py: Python<'_>,
    simulator: impl FnOnce() -> simulator::Result<T> + Send,
) -> PyResult<T> {
    py.detach(|| catch(simulator)).map_err(to_exception)
}

/// Turns a panic into an error.
pub fn catch<T>(simulator: impl FnOnce() -> simulator::Result<T>) -> simulator::Result<T> {
    // Nothing is left half changed for others to see: what the simulator borrows or locks it
    // releases when it unwinds, and the documentation says not to go on after this exception.
    catch_unwind(AssertUnwindSafe(simulator)).unwrap_or_else(|panic| {
        let reason = panic
            .downcast_ref::<String>()
            .map(String::as_str)
            .or_else(|| panic.downcast_ref::<&str>().copied())
            .unwrap_or("unknown reason");
        Err(Error::Internal(format!("JuPedSim panicked: {reason}")))
    })
}

pub fn simulation_error(message: impl Into<String>) -> PyErr {
    to_exception(Error::Simulation(message.into()))
}

pub fn not_found(message: impl Into<String>) -> PyErr {
    to_exception(Error::NotFound(message.into()))
}

pub fn invalid_value(message: impl Into<String>) -> PyErr {
    to_exception(Error::InvalidValue(message.into()))
}

pub fn invalid_type(message: impl Into<String>) -> PyErr {
    to_exception(Error::InvalidType(message.into()))
}

pub fn internal_error(message: impl Into<String>) -> PyErr {
    to_exception(Error::Internal(message.into()))
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let py = m.py();
    let types = exceptions(py)?;
    m.add("SimulationError", &types.simulation_error)?;
    m.add("NotFoundError", &types.not_found_error)?;
    m.add("InvalidValueError", &types.invalid_value_error)?;
    m.add("InvalidTypeError", &types.invalid_type_error)?;
    m.add("JupedsimInternalError", &types.internal_error)
}
