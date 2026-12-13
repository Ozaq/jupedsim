// SPDX-License-Identifier: LGPL-3.0-or-later
//! Threads that help the calling thread with work that can be divided.
//!
//! The threads are shared: all [`Workers`] of the same number use the same ones. They start when they
//! are first needed, and end when the last `Workers` that used them is dropped. So neither many
//! simulations nor simulations that never need help leave idle threads behind. If several simulations
//! ask for help at once, each gets what is free, and its own thread does the rest.

use std::{
    collections::BTreeMap,
    fmt::{self, Debug, Formatter},
    sync::{
        Arc, Mutex, MutexGuard, PoisonError, Weak,
        atomic::{AtomicU64, Ordering},
    },
};

use rayon::{ThreadPool, ThreadPoolBuilder};

use crate::{
    error::{Error, Result},
    log_warning,
};

/// How often the process is the child of a fork, i.e. the copy of another process, since the simulator
/// was loaded.
static FORKS: AtomicU64 = AtomicU64::new(0);

/// To be called in a process that was forked from one using the simulator, before anything else is. A
/// fork copies only the thread that called it: whoever waits for another one would wait forever.
pub fn process_was_forked() {
    FORKS.fetch_add(1, Ordering::Relaxed);
}

/// Equal as long as the threads started when one of the numbers was taken are in this process.
pub fn process_generation() -> u64 {
    FORKS.load(Ordering::Relaxed)
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    // What is locked here is valid at any time.
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The threads shared by all [`Workers`] of one number.
struct Pool {
    /// `None` only while it is dropped.
    threads: Option<ThreadPool>,
    process_generation: u64,
}

impl Pool {
    fn new(worker_count: usize) -> Result<Self> {
        let threads = ThreadPoolBuilder::new()
            .num_threads(worker_count)
            .thread_name(|index| format!("jupedsim-worker-{index}"))
            .build()
            .map_err(|error| Error::Simulation(error.to_string()))?;
        Ok(Self {
            threads: Some(threads),
            process_generation: process_generation(),
        })
    }

    /// The one for `worker_count` threads. Creates it if nobody uses one.
    fn shared(worker_count: usize) -> Result<Arc<Self>> {
        static POOLS: Mutex<BTreeMap<usize, Weak<Pool>>> = Mutex::new(BTreeMap::new());
        let existing = |pools: &BTreeMap<usize, Weak<Self>>| {
            let pool = pools.get(&worker_count).and_then(Weak::upgrade);
            pool.filter(|pool| pool.is_alive())
        };
        if let Some(pool) = existing(&lock(&POOLS)) {
            return Ok(pool);
        }
        // Not under the lock, which a fork would copy: it is held for as short as possible.
        let pool = Arc::new(Self::new(worker_count)?);
        let mut pools = lock(&POOLS);
        if let Some(created_meanwhile) = existing(&pools) {
            return Ok(created_meanwhile);
        }
        pools.retain(|_, pool| pool.strong_count() > 0);
        pools.insert(worker_count, Arc::downgrade(&pool));
        Ok(pool)
    }

    fn is_alive(&self) -> bool {
        self.process_generation == process_generation()
    }
}

impl Drop for Pool {
    /// Asks the threads to end and does not wait for them, so this is fine on any thread, whatever it
    /// holds.
    fn drop(&mut self) {
        let threads = self.threads.take();
        if !self.is_alive() {
            #[expect(
                clippy::mem_forget,
                reason = "asking threads that do not exist takes their locks, which nobody releases"
            )]
            std::mem::forget(threads);
        }
    }
}

enum Threads {
    NotNeededYet,
    Running(Arc<Pool>),
    /// The system does not give us that many.
    Unavailable,
}

/// Up to [`Self::count`] threads that help the one that calls.
pub struct Workers {
    count: usize,
    threads: Mutex<Threads>,
}

impl Debug for Workers {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Workers").field(&self.count).finish()
    }
}

/// The same number, hence the same threads once the clone needs them.
impl Clone for Workers {
    fn clone(&self) -> Self {
        Self {
            count: self.count,
            threads: Mutex::new(Threads::NotNeededYet),
        }
    }
}

impl Workers {
    /// Far more than any machine has use for. Catches a number that was meant to be something else.
    pub const MAX_COUNT: usize = 1024;

    pub fn new(count: usize) -> Result<Self> {
        if count > Self::MAX_COUNT {
            return Err(Error::InvalidValue(format!(
                "worker_count must be at most {}, got {count}.",
                Self::MAX_COUNT
            )));
        }
        Ok(Self {
            count,
            threads: Mutex::new(Threads::NotNeededYet),
        })
    }

    /// None: the calling thread does everything.
    pub const fn none() -> Self {
        Self {
            count: 0,
            threads: Mutex::new(Threads::NotNeededYet),
        }
    }

    pub fn count(&self) -> usize {
        self.count
    }

    /// Calls `work` on this thread and, at the same time, on up to `helpers` others, and returns when
    /// all calls have returned. `work` has to divide the work itself, e.g. by taking the next part of
    /// it until none is left, and must not rely on being called more than once: other simulations may
    /// keep the threads busy, or there may be none.
    pub fn work_together(&self, helpers: usize, work: impl Fn() + Sync) -> Result<()> {
        let pool = match helpers {
            0 => None,
            _ => self.pool()?,
        };
        match pool.as_deref().and_then(|pool| pool.threads.as_ref()) {
            Some(threads) => threads.in_place_scope(|scope| {
                for _ in 0..helpers.min(self.count) {
                    scope.spawn(|_| work());
                }
                work();
            }),
            None => work(),
        }
        Ok(())
    }

    /// `None` if there are no threads to be had. Fails only if logging that does.
    fn pool(&self) -> Result<Option<Arc<Pool>>> {
        if self.count == 0 {
            return Ok(None);
        }
        let error = {
            let mut threads = lock(&self.threads);
            match &*threads {
                Threads::Running(pool) if pool.is_alive() => return Ok(Some(Arc::clone(pool))),
                Threads::Unavailable => return Ok(None),
                Threads::NotNeededYet | Threads::Running(_) => {}
            }
            match Pool::shared(self.count) {
                Ok(pool) => {
                    *threads = Threads::Running(Arc::clone(&pool));
                    return Ok(Some(pool));
                }
                Err(error) => {
                    *threads = Threads::Unavailable;
                    error
                }
            }
        };
        log_warning!(
            "Cannot start {} worker threads, going on without them: {error}",
            self.count
        )?;
        Ok(None)
    }
}
