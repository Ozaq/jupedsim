// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::{intern, prelude::*};
use simulator::logger::{self, Level};

use crate::{
    conversion::{Arg, Callable},
    errors::from_exception,
    turns::run_python,
};

/// Without a callable, the messages are dropped.
fn set_callback(level: Level, callback: Option<Arg<Callable>>) {
    match callback {
        Some(Arg(Callable(callback))) => logger::set_callback(level, move |message| {
            run_python(|py| callback.call1(py, (message,)))
                .map(drop)
                .map_err(from_exception)
        }),
        None => logger::clear_callback(level),
    }
}

/// Set receiver for debug messages.
///
/// Args:
///     fn: Callable that receives each message as a string.
#[pyfunction]
#[pyo3(signature = (r#fn))]
fn set_debug_callback(r#fn: Option<Arg<Callable>>) {
    set_callback(Level::Debug, r#fn);
}

/// Set receiver for info messages.
///
/// Args:
///     fn: Callable that receives each message as a string.
#[pyfunction]
#[pyo3(signature = (r#fn))]
fn set_info_callback(r#fn: Option<Arg<Callable>>) {
    set_callback(Level::Info, r#fn);
}

/// Set receiver for warning messages.
///
/// Args:
///     fn: Callable that receives each message as a string.
#[pyfunction]
#[pyo3(signature = (r#fn))]
fn set_warning_callback(r#fn: Option<Arg<Callable>>) {
    set_callback(Level::Warning, r#fn);
}

/// Set receiver for error messages.
///
/// Args:
///     fn: Callable that receives each message as a string.
#[pyfunction]
#[pyo3(signature = (r#fn))]
fn set_error_callback(r#fn: Option<Arg<Callable>>) {
    set_callback(Level::Error, r#fn);
}

/// The callbacks must not outlive the interpreter.
#[pyfunction]
fn clear_callbacks() {
    logger::clear_all_callbacks();
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let py = m.py();
    py.import("atexit")?.call_method1(
        intern!(py, "register"),
        (wrap_pyfunction!(clear_callbacks, py)?,),
    )?;
    m.add_function(wrap_pyfunction!(set_debug_callback, m)?)?;
    m.add_function(wrap_pyfunction!(set_info_callback, m)?)?;
    m.add_function(wrap_pyfunction!(set_warning_callback, m)?)?;
    m.add_function(wrap_pyfunction!(set_error_callback, m)?)
}
