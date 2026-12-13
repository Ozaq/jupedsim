// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::prelude::*;
use simulator::tracing::{self, Category};

use crate::{conversion::Arg, errors::call};

/// Enable the profiler.
///
/// Starts a tracing session that records events from the simulator core and
/// from Python into a temporary trace file. Does nothing if the profiler
/// is already enabled.
#[pyfunction]
fn enable_tracing() {
    tracing::enable();
}

/// Disable the profiler.
///
/// The recorded trace is discarded; use :func:`dump_traces` to keep it.
#[pyfunction]
fn disable_tracing() {
    tracing::disable();
}

/// Check if the profiler is enabled.
///
/// Returns:
///     ``True`` while a tracing session is running.
#[pyfunction]
fn is_tracing_enabled() -> bool {
    tracing::is_enabled()
}

/// Starts a named trace event.
///
/// Close it with :func:`end_trace_event`; events nest.
///
/// Args:
///     name: Name of the trace event.
#[pyfunction]
fn start_trace_event(name: Arg<String>) {
    tracing::begin_event(Category::Python, &name.0);
}

/// Ends the last started trace event on the calling thread.
#[pyfunction]
fn end_trace_event() {
    tracing::end_event(Category::Python);
}

/// Dump traces to file.
///
/// Stops the tracing session, saves the trace to ``filename`` and resets
/// the profiler so a new session can be started with
/// :func:`enable_tracing`. Writes nothing if tracing is not enabled. If
/// the trace cannot be saved, the trace is lost and the failure is
/// reported through the error callback (see :func:`set_error_callback`);
/// without one the failure is silent.
///
/// Args:
///     filename: Path of the trace file to write.
#[pyfunction]
fn dump_traces(filename: Arg<String>) -> PyResult<()> {
    call(|| tracing::dump_and_reset(&filename.0))
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(enable_tracing, m)?)?;
    m.add_function(wrap_pyfunction!(disable_tracing, m)?)?;
    m.add_function(wrap_pyfunction!(is_tracing_enabled, m)?)?;
    m.add_function(wrap_pyfunction!(start_trace_event, m)?)?;
    m.add_function(wrap_pyfunction!(end_trace_event, m)?)?;
    m.add_function(wrap_pyfunction!(dump_traces, m)?)
}
