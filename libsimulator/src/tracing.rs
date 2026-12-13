// SPDX-License-Identifier: LGPL-3.0-or-later
//! Traces of what the simulator does, in the Perfetto format.
//!
//! There is one profiler per process. Recording an event costs next to nothing while it is
//! disabled.
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use std::marker::PhantomData;

/// Where an event comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Category {
    /// "C++": the simulator core. The name stays, so that traces stay comparable.
    Core,
    /// "Python"
    Python,
}

/// Starts a tracing session that records into a temporary file. Does nothing if tracing is already
/// enabled.
pub fn enable() {
    todo!()
}

/// Ends the tracing session and discards its trace.
pub fn disable() {
    todo!()
}

pub fn is_enabled() -> bool {
    todo!()
}

/// Ends the tracing session and saves its trace to `filename`. Does nothing if there is none. If
/// the trace cannot be saved it is lost, and that is logged as an error: "Failed to save Perfetto
/// trace to: {filename}".
pub fn dump_and_reset(filename: &str) {
    todo!()
}

/// Begins an event on the calling thread. It lasts until the matching [`end_event`]; events nest.
pub fn begin_event(category: Category, name: &str) {
    todo!()
}

/// Ends the last event begun on the calling thread.
pub fn end_event(category: Category) {
    todo!()
}

/// Ends its event when it goes out of scope, see [`event`].
#[must_use]
pub struct EventGuard {
    /// Events belong to the thread they began on.
    not_send: PhantomData<*const ()>,
}

impl Drop for EventGuard {
    fn drop(&mut self) {
        end_event(Category::Core);
    }
}

/// An event of the simulator core that lasts until the guard returned goes out of scope.
pub fn event(name: &'static str) -> EventGuard {
    todo!()
}
