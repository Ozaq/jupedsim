// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use std::{
    cell::{Cell, RefCell},
    collections::{BTreeMap, HashMap},
    time::Instant,
};

/// The start time and duration of a timer. The duration is summed, hence multiple calls to start and
/// stop will accumulate the duration in microseconds.
#[derive(Clone, Copy, Debug, Default)]
pub struct TimerEntry {
    /// When the timer was started, while it is running.
    started_at: Option<Instant>,
    /// It is updated with the time elapsed since the last start time when the timer is stopped.
    duration_in_microseconds: u64,
}

impl TimerEntry {
    /// Starts the timer. If it is already running, this function does nothing.
    pub fn start(&mut self) {
        todo!()
    }

    /// Stops the timer. If it is not running, this function does nothing.
    /// Upon stopping, the duration is updated with the time elapsed since it was started.
    pub fn stop(&mut self) {
        todo!()
    }

    /// The duration in microseconds. If the timer is still running, the duration until now.
    pub fn duration_in_microseconds(&self) -> u64 {
        todo!()
    }
}

/// Named timers. Its methods take `&self`, as timers nest: one is running while others are started.
#[derive(Debug, Default)]
pub struct Timer {
    /// Timer probes with a log level higher than this will not be active and will not record time.
    log_level: Cell<i32>,
    entries: RefCell<HashMap<String, TimerEntry>>,
}

/// Stops a timer probe when it goes out of scope, see [`Timer::scoped_timer_probe`].
#[must_use]
pub struct ScopedTimerProbeGuard<'a> {
    /// `None` if the log level of the timer probe is higher than the log level of the timer, in
    /// which case the guard does nothing.
    timer: Option<&'a Timer>,
    name: &'static str,
}

impl Drop for ScopedTimerProbeGuard<'_> {
    fn drop(&mut self) {
        if let Some(timer) = self.timer {
            timer.pop_timer_probe(self.name);
        }
    }
}

impl Timer {
    pub fn new() -> Self {
        Self::default()
    }

    /// Starts the timer probe with the given name and log level, and stops it when the guard
    /// returned goes out of scope.
    pub fn scoped_timer_probe(
        &self,
        name: &'static str,
        log_level: i32,
    ) -> ScopedTimerProbeGuard<'_> {
        todo!()
    }

    /// Starts a timer probe with the given name.
    /// If `log_level` is higher than the log level of the timer, the timer probe will not be active
    /// and will not record time.
    /// If a timer probe with the same name already exists, that timer probe will be restarted.
    pub fn push_timer_probe(&self, name: &str, log_level: i32) {
        todo!()
    }

    /// Stops the timer probe with the given name.
    /// If the timer probe does not exist, this function does nothing.
    /// Upon stopping the timer probe, its duration is updated with the time elapsed since it was
    /// started.
    pub fn pop_timer_probe(&self, name: &str) {
        todo!()
    }

    /// The duration of the timer probe in microseconds. If it is still running, the duration until
    /// now; if it does not exist, 0.
    pub fn duration(&self, name: &str) -> u64 {
        todo!()
    }

    /// The durations of all timer probes in microseconds, by name, see [`Self::duration`].
    /// PST: I choose a map here so that we always have the same order of entries when printing them.
    pub fn durations(&self) -> BTreeMap<String, u64> {
        todo!()
    }

    /// Sets the log level for the timer. Timer probes with a log level higher than the set log level
    /// will not be active and will not record time.
    pub fn set_log_level(&self, level: i32) {
        self.log_level.set(level);
    }

    pub fn log_level(&self) -> i32 {
        self.log_level.get()
    }
}
