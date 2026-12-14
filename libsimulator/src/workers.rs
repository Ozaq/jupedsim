// SPDX-License-Identifier: LGPL-3.0-or-later
//! Threads that help the calling thread with work that can be divided.
//!
//! The threads are shared: all [`Workers`] of the same number use the same ones. They start when they
//! are first needed, and end when the last `Workers` that used them is dropped. So neither many
//! simulations nor simulations that never need help leave idle threads behind.
//!
//! They help one calling thread at a time. Whoever finds them taken works alone: to wait for threads that
//! are busy with the work of another simulation can take far longer than to do without them.
//!
//! Worker threads never log, since a callback may need what the calling thread holds, e.g. the
//! interpreter lock of Python: everything that runs on them runs in [`logger::capture`], and the calling
//! thread hands the messages on.

use std::{
    any::Any,
    collections::BTreeMap,
    fmt::{self, Debug, Formatter},
    panic::{AssertUnwindSafe, catch_unwind, resume_unwind},
    sync::{
        Arc, Mutex, MutexGuard, PoisonError, TryLockError, Weak,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use rayon::{ThreadPool, ThreadPoolBuilder};

use crate::{
    error::{Error, Result},
    log_warning,
    logger::{self, Message},
    tracing,
};

/// What a worker thread has to take off the calling one to be worth waking.
const WORTH_A_WORKER: Duration = Duration::from_micros(30);

/// Into how many parts work is divided, per thread. Agents in a crowd take several times as long as
/// those that walk alone, and some cores are slower than others: whoever is done early takes another
/// part.
const PARTS_PER_THREAD: usize = 16;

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

/// Whether the calling thread leaves all work to the workers.
static ALL_TO_WORKERS: AtomicBool = AtomicBool::new(false);

/// For tests: from now on, workers do all work that can be divided, however little it is, and the thread
/// that calls does none of it unless there are no workers to be had. Normally it depends on how fast the
/// machine is at the moment whether they get to do anything.
pub fn leave_all_to_workers(all: bool) {
    ALL_TO_WORKERS.store(all, Ordering::Relaxed);
}

/// Locks `mutex`, which guards something that is valid at any time, also if somebody panicked.
pub(crate) fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The threads shared by all [`Workers`] of one number.
struct Pool {
    /// `None` only while it is dropped.
    threads: Option<ThreadPool>,
    /// Locked while they help somebody.
    taken: Mutex<()>,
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
            taken: Mutex::new(()),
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

    /// `None` while the threads help somebody else.
    fn take(&self) -> Option<Help<'_>> {
        let taken = match self.taken.try_lock() {
            Ok(taken) => taken,
            Err(TryLockError::Poisoned(error)) => error.into_inner(),
            Err(TryLockError::WouldBlock) => return None,
        };
        let threads = self.threads.as_ref()?;
        Some(Help {
            threads,
            _taken: taken,
        })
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

/// What a part of the work led to besides changed items, if anything.
struct Incident {
    part: usize,
    messages: Vec<Message>,
    outcome: std::result::Result<Result<()>, Box<dyn Any + Send>>,
}

/// The threads of a [`Pool`], while they help the thread that has this.
struct Help<'a> {
    threads: &'a ThreadPool,
    _taken: MutexGuard<'a, ()>,
}

impl Help<'_> {
    /// [`Workers::work_together`] with `helpers` of the threads.
    fn work_together(self, helpers: usize, work: impl Fn() + Sync) -> Result<()> {
        let messages = Mutex::new(Vec::new());
        let work = || {
            let ((), logged) = logger::capture(&work);
            lock(&messages).extend(logged);
        };
        self.threads.in_place_scope(|scope| {
            for _ in 0..helpers {
                scope.spawn(|_| work());
            }
            if !ALL_TO_WORKERS.load(Ordering::Relaxed) {
                work();
            }
        });
        // Others can have the threads while the callbacks run.
        drop(self);
        let messages = messages
            .into_inner()
            .unwrap_or_else(PoisonError::into_inner);
        messages.iter().try_for_each(Message::log)
    }

    /// [`Workers::try_for_each`] with `helpers` of the threads. `first` is the index of the first one of
    /// `items`.
    ///
    /// What would tell the order in which they were done is put back in order afterwards, on this
    /// thread.
    fn try_for_each<T: Send>(
        self,
        name: &'static str,
        helpers: usize,
        first: usize,
        items: &mut [T],
        work: impl Fn(usize, &mut T) -> Result<()> + Sync,
    ) -> Result<()> {
        let part_size = items
            .len()
            .div_ceil((helpers + 1) * PARTS_PER_THREAD)
            .max(1);
        let parts = Mutex::new(items.chunks_mut(part_size).enumerate());
        let incidents = Mutex::new(Vec::new());
        let failed = AtomicBool::new(false);

        self.work_together(helpers, || {
            let _event = tracing::event(name);
            // Parts are taken in order. So once one failed, all before it are in work or done, and
            // only those are needed to know the first error.
            while !failed.load(Ordering::Relaxed) {
                let taken = lock(&parts).next();
                let Some((part, items)) = taken else {
                    break;
                };
                let (outcome, messages) = logger::capture(|| {
                    catch_unwind(AssertUnwindSafe(|| {
                        let mut items = (first + part * part_size..).zip(items);
                        items.try_for_each(|(index, item)| work(index, item))
                    }))
                });
                if !matches!(outcome, Ok(Ok(()))) {
                    failed.store(true, Ordering::Relaxed);
                } else if messages.is_empty() {
                    continue;
                }
                let incident = Incident {
                    part,
                    messages,
                    outcome,
                };
                lock(&incidents).push(incident);
            }
        })?;

        let mut incidents = incidents
            .into_inner()
            .unwrap_or_else(PoisonError::into_inner);
        incidents.sort_unstable_by_key(|incident| incident.part);
        for incident in incidents {
            incident.messages.iter().try_for_each(Message::log)?;
            incident
                .outcome
                .unwrap_or_else(|panic| resume_unwind(panic))?;
        }
        Ok(())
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

    /// Calls `work` with every item and its index, with the help of the workers if that is work enough.
    ///
    /// The outcome is the same as if this thread did it alone, item by item up to the first one that
    /// fails, provided that `work` only changes the item it is called with. Messages are logged on this
    /// thread, in the order of the items; a panic counts as an error. Only after an error more items
    /// than that may have changed. `name` is that of the trace events for what each thread does.
    pub fn try_for_each<T: Send>(
        &self,
        name: &'static str,
        items: &mut [T],
        work: impl Fn(usize, &mut T) -> Result<()> + Sync,
    ) -> Result<()> {
        let count = items.len();
        let started = Instant::now();
        // How long an item takes differs a lot between models, crowds and machines. So this thread
        // begins alone, and looks after 4, 8, 16, ... items how much the others will probably be, and
        // whether the workers are free.
        let mut done = 0;
        let mut look_at = 4;
        while done < count {
            let worth = if ALL_TO_WORKERS.load(Ordering::Relaxed) {
                self.count
            } else if done > 0 {
                let left = started.elapsed().as_secs_f64() / done as f64 * (count - done) as f64;
                (left / WORTH_A_WORKER.as_secs_f64()) as usize
            } else {
                0
            };
            let helpers = worth.min(self.count);
            if helpers > 0
                && let Some(pool) = self.pool()?
                && let Some(help) = pool.take()
            {
                return help.try_for_each(name, helpers, done, &mut items[done..], work);
            }

            let until = count.min(look_at);
            let mut indices = done..until;
            indices.try_for_each(|index| work(index, &mut items[index]))?;
            done = until;
            look_at *= 2;
        }
        Ok(())
    }

    /// Calls `work` on this thread and, at the same time, on up to `helpers` others, and returns when
    /// all calls have returned. `work` has to divide the work itself, e.g. by taking the next part of
    /// it until none is left, and must not rely on being called more than once: the workers may be
    /// helping another simulation, or there may be none. What it logs is handed on afterwards, on this
    /// thread.
    pub fn work_together(&self, helpers: usize, work: impl Fn() + Sync) -> Result<()> {
        let helpers = if ALL_TO_WORKERS.load(Ordering::Relaxed) {
            self.count
        } else {
            helpers.min(self.count)
        };
        if helpers > 0
            && let Some(pool) = self.pool()?
            && let Some(help) = pool.take()
        {
            return help.work_together(helpers, work);
        }
        work();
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
