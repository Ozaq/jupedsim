// SPDX-License-Identifier: LGPL-3.0-or-later
//! Named timers, optionally paired with trace events.

use std::{
    collections::{BTreeMap, HashMap},
    sync::{
        Mutex, MutexGuard, PoisonError,
        atomic::{AtomicI32, Ordering},
    },
    time::Instant,
};

use crate::tracing::{self, EventGuard};

/// Microseconds since `since`, truncated like `duration_cast` in the C++.
fn microseconds_since(since: Instant) -> u64 {
    u64::try_from(since.elapsed().as_micros()).unwrap_or(u64::MAX)
}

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
        if self.started_at.is_none() {
            self.started_at = Some(Instant::now());
        }
    }

    /// Stops the timer. If it is not running, this function does nothing.
    /// Upon stopping, the duration is updated with the time elapsed since it was started.
    pub fn stop(&mut self) {
        if let Some(started_at) = self.started_at.take() {
            self.duration_in_microseconds += microseconds_since(started_at);
        }
    }

    /// The duration in microseconds. If the timer is still running, the duration until now.
    pub fn duration_in_microseconds(&self) -> u64 {
        self.duration_in_microseconds + self.started_at.map_or(0, microseconds_since)
    }
}

/// Named timers. Its methods take `&self`, as timers nest: one is running while others are started.
/// None of them holds the lock of the entries across a call into foreign code, and the guards of
/// [`Timer::scoped_timer_probe`] only take it when they start and stop.
#[derive(Debug, Default)]
pub struct Timer {
    /// Timer probes with a log level higher than this will not be active and will not record time.
    log_level: AtomicI32,
    entries: Mutex<HashMap<String, TimerEntry>>,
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

/// Stops a timer probe and ends a trace event when it goes out of scope, see
/// [`Timer::scoped_timer_and_trace`].
#[must_use]
pub struct ScopedTimerAndTraceGuard<'a> {
    // The fields drop in declaration order: the event ends before the probe stops, as in the C++.
    _event: EventGuard,
    _probe: ScopedTimerProbeGuard<'a>,
}

impl Timer {
    pub fn new() -> Self {
        Self::default()
    }

    /// A timer without entries that records what this one does.
    pub fn fresh(&self) -> Self {
        let timer = Self::new();
        timer.set_log_level(self.log_level());
        timer
    }

    /// The entries stay valid even if somebody panicked while holding the lock.
    fn entries(&self) -> MutexGuard<'_, HashMap<String, TimerEntry>> {
        self.entries.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Starts the timer probe with the given name and log level, and stops it when the guard
    /// returned goes out of scope. The guard does not lock the entries in between.
    pub fn scoped_timer_probe(
        &self,
        name: &'static str,
        log_level: i32,
    ) -> ScopedTimerProbeGuard<'_> {
        let active = log_level <= self.log_level();
        if active {
            self.push_timer_probe(name, log_level);
        }
        ScopedTimerProbeGuard {
            timer: active.then_some(self),
            name,
        }
    }

    /// Like [`Self::scoped_timer_probe`], and also records a trace event of the same name for the
    /// time the guard lives, whatever the log level (`JPS_SCOPED_TIMER_AND_TRACE` of the C++).
    pub fn scoped_timer_and_trace(
        &self,
        name: &'static str,
        log_level: i32,
    ) -> ScopedTimerAndTraceGuard<'_> {
        let probe = self.scoped_timer_probe(name, log_level);
        ScopedTimerAndTraceGuard {
            _event: tracing::event(name),
            _probe: probe,
        }
    }

    /// Starts a timer probe with the given name.
    /// If `log_level` is higher than the log level of the timer, the timer probe will not be active
    /// and will not record time.
    /// If a timer probe with the same name is already running, this function does nothing.
    pub fn push_timer_probe(&self, name: &str, log_level: i32) {
        if log_level > self.log_level() {
            return;
        }
        let mut entries = self.entries();
        match entries.get_mut(name) {
            Some(entry) => entry.start(),
            None => {
                let mut entry = TimerEntry::default();
                entry.start();
                entries.insert(name.to_owned(), entry);
            }
        }
    }

    /// Stops the timer probe with the given name.
    /// If the timer probe does not exist, this function does nothing.
    /// Upon stopping the timer probe, its duration is updated with the time elapsed since it was
    /// started.
    pub fn pop_timer_probe(&self, name: &str) {
        if let Some(entry) = self.entries().get_mut(name) {
            entry.stop();
        }
    }

    /// The duration of the timer probe in microseconds. If it is still running, the duration until
    /// now; if it does not exist, 0.
    pub fn duration(&self, name: &str) -> u64 {
        self.entries()
            .get(name)
            .map_or(0, TimerEntry::duration_in_microseconds)
    }

    /// The durations of all timer probes in microseconds, by name, see [`Self::duration`].
    /// PST: I choose a map here so that we always have the same order of entries when printing them.
    pub fn durations(&self) -> BTreeMap<String, u64> {
        self.entries()
            .iter()
            .map(|(name, entry)| (name.clone(), entry.duration_in_microseconds()))
            .collect()
    }

    /// Sets the log level for the timer. Timer probes with a log level higher than the set log level
    /// will not be active and will not record time.
    pub fn set_log_level(&self, level: i32) {
        self.log_level.store(level, Ordering::Relaxed);
    }

    pub fn log_level(&self) -> i32 {
        self.log_level.load(Ordering::Relaxed)
    }
}

#[cfg(test)]
mod tests {
    use std::{thread::sleep, time::Duration};

    use super::*;

    const NAP: Duration = Duration::from_millis(5);
    const NAP_US: u64 = 5_000;

    #[test]
    fn unknown_names_have_no_duration() {
        let timer = Timer::new();
        assert_eq!(timer.duration("nope"), 0);
        assert!(timer.durations().is_empty());
        // Popping an unknown probe does nothing and creates nothing.
        timer.pop_timer_probe("nope");
        assert!(timer.durations().is_empty());
    }

    #[test]
    fn push_pop_accumulates() {
        let timer = Timer::new();
        timer.push_timer_probe("a", 0);
        sleep(NAP);
        timer.pop_timer_probe("a");
        let first = timer.duration("a");
        assert!(first >= NAP_US, "{first}");
        // Stopped timers do not advance.
        sleep(NAP);
        assert_eq!(timer.duration("a"), first);
        timer.push_timer_probe("a", 0);
        sleep(NAP);
        timer.pop_timer_probe("a");
        assert!(timer.duration("a") >= first + NAP_US);
    }

    #[test]
    fn running_timer_reports_time_until_now() {
        let timer = Timer::new();
        timer.push_timer_probe("a", 0);
        sleep(NAP);
        let first = timer.duration("a");
        assert!(first >= NAP_US);
        sleep(NAP);
        assert!(timer.duration("a") >= first + NAP_US);
    }

    #[test]
    fn push_while_running_and_double_pop_do_nothing() {
        let timer = Timer::new();
        timer.push_timer_probe("a", 0);
        sleep(NAP);
        // Does not restart.
        timer.push_timer_probe("a", 0);
        timer.pop_timer_probe("a");
        let duration = timer.duration("a");
        assert!(duration >= NAP_US);
        timer.pop_timer_probe("a");
        assert_eq!(timer.duration("a"), duration);
    }

    #[test]
    fn probes_above_the_log_level_are_not_recorded() {
        let timer = Timer::new();
        assert_eq!(timer.log_level(), 0);
        timer.push_timer_probe("quiet", 1);
        timer.pop_timer_probe("quiet");
        assert!(timer.durations().is_empty());
        timer.set_log_level(1);
        assert_eq!(timer.log_level(), 1);
        timer.push_timer_probe("quiet", 1);
        timer.pop_timer_probe("quiet");
        timer.push_timer_probe("louder", 2);
        timer.pop_timer_probe("louder");
        let durations = timer.durations();
        assert!(durations.contains_key("quiet"));
        assert!(!durations.contains_key("louder"));
    }

    #[test]
    fn negative_levels_are_always_active() {
        let timer = Timer::new();
        timer.push_timer_probe("a", -3);
        timer.pop_timer_probe("a");
        assert!(timer.durations().contains_key("a"));
    }

    #[test]
    fn durations_are_ordered_by_name() {
        let timer = Timer::new();
        for name in ["b", "c", "a"] {
            timer.push_timer_probe(name, 0);
            timer.pop_timer_probe(name);
        }
        let names: Vec<_> = timer.durations().into_keys().collect();
        assert_eq!(names, ["a", "b", "c"]);
    }

    #[test]
    fn nested_probes_are_independent() {
        let timer = Timer::new();
        timer.push_timer_probe("outer", 0);
        timer.push_timer_probe("inner", 0);
        sleep(NAP);
        timer.pop_timer_probe("inner");
        sleep(NAP);
        timer.pop_timer_probe("outer");
        assert!(timer.duration("outer") >= timer.duration("inner") + NAP_US);
    }

    #[test]
    fn scoped_probe_stops_on_drop_and_does_not_hold_a_borrow() {
        let timer = Timer::new();
        {
            let _guard = timer.scoped_timer_probe("scope", 0);
            // Calls on the same timer while the guard lives.
            timer.push_timer_probe("other", 0);
            timer.pop_timer_probe("other");
            sleep(NAP);
            assert!(timer.durations().contains_key("scope"));
        }
        let duration = timer.duration("scope");
        assert!(duration >= NAP_US);
        sleep(NAP);
        assert_eq!(timer.duration("scope"), duration);
    }

    #[test]
    fn scoped_probe_above_the_log_level_does_nothing() {
        let timer = Timer::new();
        drop(timer.scoped_timer_probe("scope", 1));
        assert!(timer.durations().is_empty());
    }

    #[test]
    fn scoped_probe_stops_even_if_the_log_level_was_lowered() {
        let timer = Timer::new();
        timer.set_log_level(1);
        let guard = timer.scoped_timer_probe("scope", 1);
        timer.set_log_level(0);
        sleep(NAP);
        drop(guard);
        let duration = timer.duration("scope");
        sleep(NAP);
        assert_eq!(timer.duration("scope"), duration);
    }

    /// `test_timer_integration_small_simulation` and the printing of `Timer.__repr__`.
    #[test]
    fn python_test_expectations() {
        let timer = Timer::new();
        timer.push_timer_probe("Total Simulation Time", 0);
        timer.push_timer_probe("integration_test", 0);
        sleep(Duration::from_millis(1));
        timer.pop_timer_probe("integration_test");
        assert!(timer.duration("integration_test") >= 1_000);
        for name in ["sleep()", "test_region()"] {
            timer.push_timer_probe(name, 0);
            sleep(Duration::from_millis(1));
            timer.pop_timer_probe(name);
        }
        // `__repr__` pops the total before reading everything.
        timer.pop_timer_probe("Total Simulation Time");
        let names: Vec<_> = timer.durations().into_keys().collect();
        assert_eq!(
            names,
            [
                "Total Simulation Time",
                "integration_test",
                "sleep()",
                "test_region()"
            ]
        );
    }

    #[test]
    fn scoped_timer_and_trace_records_both() {
        let _lock = crate::tracing::exclusive();
        crate::tracing::enable();
        let timer = Timer::new();
        {
            let _guard = timer.scoped_timer_and_trace("both", 0);
            sleep(NAP);
        }
        assert!(timer.duration("both") >= NAP_US);
        crate::tracing::disable();
    }
}
