// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    sync::atomic::{AtomicU64, Ordering},
    time::{Duration, Instant},
};

use pyo3::prelude::*;
use simulator::simulation::Simulation;

use crate::shared_simulation::SharedSimulation;

/// Decides for calls that are repeated all the time whether they release the GIL.
///
/// They should: other simulations can run at the same time then. But next to a thread that is busy with
/// Python code, getting the GIL back takes 5 ms (`sys.getswitchinterval()`), after every call. A
/// simulation whose iterations take 0.1 ms would be 50 times slower. So after such a wait, the calls
/// keep the GIL until they worked as long as they waited. This is how the interpreter shares the time
/// between threads that never release it.
#[derive(Default)]
pub struct GilShare {
    /// For how long the next calls may keep the GIL, in nanoseconds.
    owed: AtomicU64,
    /// How long the last call took, in nanoseconds.
    last: AtomicU64,
}

/// For how long simulations kept the GIL, in nanoseconds. Who waited for one of them is not owed
/// anything: otherwise simulations in several threads would go on to take turns forever.
static KEPT: AtomicU64 = AtomicU64::new(0);

/// Threads that only run short pieces of Python code return the GIL much sooner.
const LONG_WAIT: Duration = Duration::from_millis(1);

fn nanoseconds(duration: Duration) -> u64 {
    u64::try_from(duration.as_nanos()).unwrap_or(u64::MAX)
}

impl GilShare {
    pub fn call(
        &self,
        simulation: &SharedSimulation,
        py: Python<'_>,
        f: impl FnOnce(&Simulation) -> simulator::Result<()> + Send,
    ) -> PyResult<()> {
        let owed = self.owed.load(Ordering::Relaxed);
        if owed > 0 && self.last.load(Ordering::Relaxed) <= owed {
            return simulation.call(|simulation| {
                let started = Instant::now();
                let result = f(simulation);
                let taken = nanoseconds(started.elapsed());
                self.last.store(taken, Ordering::Relaxed);
                self.owed
                    .store(owed.saturating_sub(taken), Ordering::Relaxed);
                KEPT.fetch_add(taken, Ordering::Relaxed);
                result
            });
        }
        let mut ended = None;
        let result = simulation.call_detached(py, |simulation| {
            let started = Instant::now();
            let result = f(simulation);
            let now = Instant::now();
            self.last
                .store(nanoseconds(now - started), Ordering::Relaxed);
            ended = Some((now, KEPT.load(Ordering::Relaxed)));
            result
        });
        if let Some((ended, kept)) = ended {
            let kept = KEPT.load(Ordering::Relaxed).wrapping_sub(kept);
            let waited = nanoseconds(ended.elapsed()).saturating_sub(kept);
            let owed = if waited >= nanoseconds(LONG_WAIT) {
                waited
            } else {
                0
            };
            self.owed.store(owed, Ordering::Relaxed);
        }
        result
    }
}
