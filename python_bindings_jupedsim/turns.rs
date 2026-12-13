// SPDX-License-Identifier: LGPL-3.0-or-later
//! Who may work on an object while the interpreter lock is released.
//!
//! The simulator does not wait: whoever uses a simulation that is in use gets an error. Two threads of
//! Python that share one never notice as long as each call holds the interpreter lock (GIL). Long
//! calls release it. What keeps the threads apart then is [`Turns`], a lock of the object itself that
//! behaves like the GIL did:
//!
//! - Every call into the simulator takes a turn, and waits for it if it has to.
//! - A thread that runs Python code from within such a call, for a callback or a model, gives its
//!   turn back for that time, see [`run_python`]. So code that is called by the simulator can use the
//!   simulation, or wait for another thread that does. Whether that is allowed in the middle of a
//!   step is up to the simulator, as if there were no threads.
//!
//! This cannot end in a deadlock, because a thread that waits for a turn holds nothing that another
//! one needs to finish its turn: not the GIL, which is released to wait, and no other turn, as a
//! thread only has one at a time.

use std::{
    cell::RefCell,
    sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError},
};

use pyo3::{intern, prelude::*, types::PyDict};
use simulator::workers::{process_generation, process_was_forked};

/// Lets one thread after the other work on an object, in the order in which they came. Without that
/// order, a thread that calls `iterate()` again and again would never let the others in.
#[derive(Default)]
pub struct Turns {
    state: Mutex<State>,
    ended: Condvar,
}

/// Every turn has a number. The object is free if `current` is the next one to be given away.
#[derive(Default)]
struct State {
    current: u64,
    next: u64,
    process_generation: u64,
}

impl Turns {
    fn state(&self) -> MutexGuard<'_, State> {
        let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        if state.process_generation != process_generation() {
            // This process is a fork. Whoever had a turn or waited for one was another thread, which
            // is not there any more. If it was in the middle of a step, the simulator says so.
            state.process_generation = process_generation();
            state.current = state.next;
        }
        state
    }

    fn begin_if_free(&self) -> bool {
        let mut state = self.state();
        let free = state.current == state.next;
        if free {
            state.next += 1;
        }
        free
    }

    /// The calling thread must not hold the GIL: the others may need it to end their turns.
    fn wait_and_begin(&self) {
        let mut state = self.state();
        let turn = state.next;
        state.next += 1;
        while state.current != turn {
            state = self
                .ended
                .wait(state)
                .unwrap_or_else(PoisonError::into_inner);
        }
    }

    fn end(&self) {
        let mut state = self.state();
        if state.current < state.next {
            state.current += 1;
        }
        if state.current < state.next {
            drop(state);
            self.ended.notify_all();
        }
    }

    /// Runs `f`, which works on the object, when it is the turn of this thread, which holds the GIL.
    pub fn attached<R>(self: &Arc<Self>, f: impl FnOnce() -> R) -> R {
        let _turn = Turn::begin(self, true);
        f()
    }

    /// Like [`Self::attached`], without the GIL. For calls that take long: after a short one, getting
    /// the GIL back can take longer than the call, see [`GilShare`](crate::gil_share::GilShare).
    pub fn detached<R: Send>(self: &Arc<Self>, py: Python<'_>, f: impl FnOnce() -> R + Send) -> R {
        py.detach(|| {
            let _turn = Turn::begin(self, false);
            f()
        })
    }
}

thread_local! {
    /// What this thread works on.
    static WORK: RefCell<Option<Work>> = const { RefCell::new(None) };
}

struct Work {
    turns: Arc<Turns>,
    /// Whether the thread holds the GIL while it works.
    attached: bool,
}

impl Work {
    fn begin(self) {
        if !self.turns.begin_if_free() {
            if self.attached {
                Python::attach(|py| py.detach(|| self.turns.wait_and_begin()));
            } else {
                self.turns.wait_and_begin();
            }
        }
        WORK.set(Some(self));
    }

    /// Ends the turn of this thread, if it has one, and returns what it worked on.
    fn end() -> Option<Self> {
        let work = WORK.take()?;
        work.turns.end();
        Some(work)
    }
}

/// While it lives, the thread has no turn. Then it takes the next one to go on with its work.
struct Pause(Option<Work>);

impl Pause {
    fn new() -> Self {
        Self(Work::end())
    }
}

impl Drop for Pause {
    fn drop(&mut self) {
        if let Some(work) = self.0.take() {
            work.begin();
        }
    }
}

/// A turn of the calling thread, until it is dropped.
struct Turn {
    /// There is only other work if Python code runs that the simulator does not know of, e.g. because
    /// it dropped the last reference to a Python object.
    _other_work: Pause,
}

impl Turn {
    fn begin(turns: &Arc<Turns>, attached: bool) -> Self {
        let other_work = Pause::new();
        let turns = Arc::clone(turns);
        Work { turns, attached }.begin();
        Self {
            _other_work: other_work,
        }
    }
}

impl Drop for Turn {
    fn drop(&mut self) {
        Work::end();
    }
}

/// Runs Python code from within the simulator, whether or not the thread holds the GIL. All code of
/// users that the simulator calls has to go through here.
pub fn run_python<R>(f: impl FnOnce(Python<'_>) -> R) -> R {
    let _pause = Pause::new();
    Python::attach(f)
}

/// Like [`run_python`], for what can as well be left to others that hold the GIL: does nothing unless
/// this thread works and holds it.
pub fn run_python_if_attached(f: impl FnOnce(Python<'_>)) {
    if WORK.with_borrow(|work| work.as_ref().is_some_and(|work| work.attached)) {
        run_python(f);
    }
}

/// For `os.register_at_fork`.
#[pyfunction]
fn after_fork_in_child() {
    process_was_forked();
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let py = m.py();
    let os = py.import("os")?;
    // Windows has no forks.
    if os.hasattr(intern!(py, "register_at_fork"))? {
        let hooks = PyDict::new(py);
        hooks.set_item(
            intern!(py, "after_in_child"),
            wrap_pyfunction!(after_fork_in_child, py)?,
        )?;
        os.call_method(intern!(py, "register_at_fork"), (), Some(&hooks))?;
    }
    Ok(())
}
