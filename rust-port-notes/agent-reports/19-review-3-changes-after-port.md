# Review 3 changes after port

Final report of a subagent of the port, unedited. Its brief follows the report.

# Review of the post-port changes (c85e141b2..1619b653a)

## Verdict

The numerical side holds up: I found no result that depends on worker count, forks, history or ids, and no difference to the C++ beyond the logged V10 error texts. The concurrency side does not yet: there is one real deadlock, one design flaw in the shared worker pool that makes simulations slow each other down, and a race in the Python wrapper's record bookkeeping. None of them touches results. I would fix findings 1 to 3 before the owner looks; the rest is documentation, small API gaps and test gaps.

The repository, its worktrees, the reference and its build are untouched (`git status` clean at 1619b653a). All work was in `/private/tmp/claude-501/s/106087972728/scratchpad/review3`.

## Findings

### 1. Deadlock: a worker thread calls a Python log callback while `iterate()` holds the GIL (medium-high, confirmed by run)

- **Where:** `/Users/kkratz/workspaces/jps/worktrees/rust-port/libsimulator/src/workers.rs:241`. `let _event = tracing::event(name);` runs on every helper thread outside `logger::capture` (which starts at line 249).
- **Cause:** when the trace file cannot be written, `report_failure` (`/Users/kkratz/workspaces/jps/worktrees/rust-port/libsimulator/src/tracing.rs:187-192`, called from lines 268 and 297) calls `log_error!` on the worker. The error callback goes through `run_python` and waits for the GIL. The calling thread holds the GIL and waits for the worker in `in_place_scope` (`workers.rs:292`).
- **When the caller holds the GIL:** with a Python model (`/Users/kkratz/workspaces/jps/worktrees/rust-port/python_bindings_jupedsim/simulation.rs:397`), or with a built-in model next to a busy Python thread (the "owed" branch in `/Users/kkratz/workspaces/jps/worktrees/rust-port/python_bindings_jupedsim/gil_share.rs:47-48`).
- **How it shows:** `iterate()` never returns. It needs tracing on, a failing trace write, an error callback and `worker_count > 0`. Reproduced both ways, each hanging with `jupedsim-worker-5` stuck without a Python frame:
  - `/private/tmp/claude-501/s/106087972728/scratchpad/review3/t/t1_trace_fail.py py`
  - `/private/tmp/claude-501/s/106087972728/scratchpad/review3/t/scen.py owed_trace_fail`
- **Same root, milder:** with a built-in model and no busy thread there is no hang, but the error callback runs on worker threads (`t1_trace_fail.py cfs` printed `Dummy-N` thread names). That contradicts the contract in `workers.rs` ("Messages are logged on this thread").
- **Fix:** tracing should never log from `begin`/`end`. Remember the failure and report it from `disable_tracing`/`dump_traces`, or at least create and drop the event inside a capture and add its messages to the incidents.
- **Related, not a bug today:** `solve_together` (`/Users/kkratz/workspaces/jps/worktrees/rust-port/libsimulator/src/tactical_decision_system.rs:76`) runs on workers with no capture at all. Nothing there logs now; the first log line added to the floor field solver would reopen this. Wrap it too.
- No test covers a trace failure with workers.

### 2. Simulations with the same `worker_count` delay each other through the shared pool (medium, confirmed by run)

- **Where:** `workers.rs:286-301` and the pool sharing in `pool()` at line 304.
- **Cause:** `in_place_scope` returns only when every spawned helper task has run. The tasks queue behind whatever other simulations put on the same pool.
- **How it shows** (`/private/tmp/claude-501/s/106087972728/scratchpad/review3/t/couple.py`): simulation A has 2500 agents and takes 2.2 ms per iteration. While simulation B solves six floor fields (153 ms):

  | A's `worker_count` | B's `worker_count` | A's slowest iteration |
  |---|---|---|
  | 2 | 2 (same pool) | 154.8 ms |
  | 3 | 2 | 3.2 ms |
  | 0 | 2 | 5.8 ms |

- **Why it matters:** this hits the advertised fork use case. Forks inherit `worker_count`, so branches run in threads all share one pool. It also breaks "nothing slower than without workers" for that case.
- **Fix:** give each simulation its own lazily started pool and delete the `POOLS` sharing. That is simpler; what is lost is more threads when many forks with workers iterate at once. Alternatively keep sharing and document it, but I would take it out.

### 3. `reached_targets()` returns duplicates when another thread adds agents (medium-low, confirmed by run)

- **Where:** `/Users/kkratz/workspaces/jps/worktrees/rust-port/python_modules/jupedsim/jupedsim/simulation.py:440` (`add_agent`) and `:678-680` (`iterate`).
- **Cause:** `_native_reached_seen` and `_reached_targets` are updated in Python outside the turn. `iterate()` now releases the GIL, so an `add_agent` in another thread lands between `_obj.iterate()` and the reset to 0 almost every time.
- **How it shows** (`/private/tmp/claude-501/s/106087972728/scratchpad/review3/t/reached.py`): the iterating thread got 1648 duplicate records out of 3761 (2505 of 5019 with the default switch interval). The user guide says the records are "only useful for the one that iterates", and for that thread they are wrong.
- **Fix:** do this bookkeeping in the binding under the turn, e.g. let the native `iterate` and `add_agent` return the new records.

### 4. With a custom model, other threads get errors instead of taking turns (low-medium, confirmed by run; documentation or behaviour)

- The user guide and the `iterate` docstring say several threads "take turns". With a Python model the turn is handed back during callbacks and during `deepcopy` in `fork()`.
- `/private/tmp/claude-501/s/106087972728/scratchpad/review3/t/fork2.py`: while another thread forked, 50 of 50 `iterate()` calls raised `SimulationError: iterate is not allowed while fork is running`.
- The reverse, by reading only: a `fork()` or `add_agent` from another thread during a model callback should raise "not allowed while iterate is running" in the same way.
- The `fork()` docstring says "when called by a model", which is too narrow.
- **Fix:** say so in the docs, or let other threads wait and only let the calling thread re-enter.

### 5. `fork()` of a `Simulation` subclass returns a half-built object (low, confirmed by run)

- **Where:** `simulation.py:215`, `type(self).__new__(type(self))`. Attributes a subclass sets in `__init__` are missing in the fork (`AttributeError: 'MySim' object has no attribute 'extra'`).
- **Fix:** copy the remaining `__dict__` entries, or document it.

### 6. A custom model that refers to its simulation keeps it alive forever, also after `close()` (low, confirmed by run; not new)

- `/private/tmp/claude-501/s/106087972728/scratchpad/review3/t/leak.py`: with `model.sim = sim`, neither the original nor a fork is ever freed. The original leaks too, so this predates the changes.
- `fork()` now advertises such references ("becomes one to the copy"), so every fork leaks.
- **Fix:** have `close()` drop the Python model and states, or implement `__traverse__`/`__clear__`.

### 7. After `os.fork()`, a simulation that another thread was iterating is unusable in the child (low, confirmed by run)

- Every call answers "… is not allowed while iterate is running". That is unavoidable, but the message misleads. New simulations, idle ones and their forks work in the child, workers included.
- **Fix:** one sentence in the user guide.

### 8. Test gaps

- **Two parametrisations cannot fail.** `test_a_log_callback_can_wait_for_a_thread_that_uses_the_simulation[2]` (`/Users/kkratz/workspaces/jps/worktrees/rust-port/python_modules/jupedsim/tests/test_threads.py:441`) uses 3 agents. The first 4 items are always done serially, so workers never run. I built a mutant in which the parallel path returns an error: this test still passed, and 22 other tests in `test_threads.py` failed.
- **The Python tests cannot tell whether the parallel path ran.** On this machine it does (see the mutant). But the path is chosen by timing (30 us threshold), so on another machine they could pass without it. A test-only switch to force it would make them firm; the Rust tests already assert the thread count.
- **CI never compares workers with the C++.** The golden run records without `--worker-count` (`/Users/kkratz/workspaces/jps/worktrees/rust-port/.github/workflows/rust-port.yml:259`). Adding a second recording costs about 40 s.
- **`!lost` skips the hard cases.** In `/Users/kkratz/workspaces/jps/worktrees/rust-port/scripts/rust_port/geometry_vectors.cpp:1161` the generator writes `!lost` where the C++ grid is wrong, and the Rust answer is then not checked (`/Users/kkratz/workspaces/jps/worktrees/rust-port/libsimulator/tests/geometry_vectors.rs:450`). The generator knows the true answer (`is_crossed`) and could record it. The committed data has no `!lost` line, so nothing is skipped today.
- `test_fork.py` never uses workers. Only one test in `test_threads.py` and the Rust tests combine the two.

## Design: what I would simplify

- **Pool sharing:** take it out (finding 2).
- **`GilShare`** (81 lines, a global counter, timing heuristics): borderline. It is also what makes finding 1 reachable with built-in models. Removing it loses throughput for small simulations next to a busy Python thread (up to 5 ms wait per iteration, per its own comment; I did not measure). I would keep it only if that case matters to users.
- **Timing-based threshold in `try_for_each`:** fine for users, but it needs the test switch above.
- **`Turns`, kept path trees, wall grid (V18), incremental neighbourhood grid, typed models:** worth their complexity. V18 is simpler than what it replaced.
- **Guide "How to add an operational model":** I followed it with a copy of the example model, in a second copy of the tree.
  - Steps 1 to 3 compiled at the first attempt; the three Rust tests passed.
  - From Python the model gave identical results with 4 workers and in a fork.
  - Wrong states and constraint violations gave the right errors.
  - Weak spot: step 3. "Copy `social_force_model.rs` and adapt it" leaves the reader alone with the `#[new]` plus `__init__` pair and a hand-written `text_signature`. A commented binding for the example model would help more than the prose.
  - I did not add the new model to the stub and test lists.

## Checked and found right

**Run:**
- Golden scenarios with `worker_count=5` against the C++ recording: 46 identical; 8 differ only in V10 error texts. `check_parity.py`: 471 arrays and 53 logs, 0 differ.
- Random scenarios (obstacles, three exits, waypoints, steering, speed field changes, add/remove/reroute), compared per iteration by hash. Plain Rust, Rust with random worker counts 1-8 plus forks, forks of forks and side forks, and plain C++ all agree, for all seven models with 150 to 1500 agents.
- Fork against original: agents, names, records, travel times, directions and speed fields are equal at the fork and after 120 iterations, for three models. Changing a fork of a fork leaves the original equal to an untouched twin.
- Custom model in a fork: the random generator is independent, and agent references in states point to the fork.
- Rust tests: `cargo test --release --workspace` without the bindings crate, all pass (one ignored on purpose).
- Python tests: `test_threads.py`, `test_fork.py`, `test_stubs.py` pass; two tests are Linux-only and skipped.
- Interpreter shutdown during `iterate` (Python model; logging with and without workers; several simulations with reader and fork threads): clean exit.
- `close()` during `iterate` from another thread: clean `SimulationError`; closing twice is fine.
- Two threads iterating each other's simulation from log callbacks: no deadlock, clean errors.
- `__del__`, `weakref.finalize` and `gc.collect()` inside model callbacks with a reader thread: no hang.
- Exceptions in log callbacks with 4 workers: each raised once, the step is abandoned, and the state afterwards equals a reference run.
- SIGINT raised in a callback and `SystemExit` from a model: propagate; the simulation stays usable.
- Three threads forking while one iterates (built-in model): 77 forks, all correct.
- Timers used from another thread during `iterate`: no errors.
- `worker_count`: 1024 works (1026 threads) with identical results; bad values give the documented `TypeError`/`ValueError`.
- The cookbook `fork.py` runs.

**Read only:**
- No new `unsafe`. `surface.hpp` refuses to compile without `CGAL_HAS_THREADS`.
- No hash map is iterated where order could reach results; no addresses, thread ids or clocks reach results. The only clock decides how work is partitioned.
- The floor field "pending rows" shortcut, the incremental grid update and dropping the previous generation in a fork are sound.
- `OnceLock` per destination: errors are cached, nothing logs inside, and a waiter cannot block the solver.
- Agent ids are drawn inside the turn and the `enter` guard, so they stay sorted.
- `check_parity.py` is unchanged and bitwise.

## Not confirmed

- `Workers::pool()` holds the `threads` mutex while creating the pool (`workers.rs:309-315`). A process fork at that instant would leave it locked in the child. I could not hit it.
- In parallel mode every message is formatted even without a callback (`logger.rs:81`). The cost was not measured.

## Not covered

- Performance, including "nothing slower on one thread": no benchmarks were allowed.
- Linux and Windows, the thread sanitizer, free-threaded Python, subinterpreters.
- Signals delivered from outside the process.
- The HDF5 writer together with threads or forks.
- The warp driver and floor field solver rewrites line by line (covered only by the runs above and the authors' vector tests).
- The path tree eviction path (`MAX_FACES_IN_TREES`) under load.
- The Sphinx build of the docs.

All reproduction scripts are in `/private/tmp/claude-501/s/106087972728/scratchpad/review3/t`; the build used is in `/private/tmp/claude-501/s/106087972728/scratchpad/review3/venv`.

---

## Brief

Review the changes made to the Rust version of JuPedSim (pedestrian simulator, ported from C++) after the port itself: typed models, new types for ids, a new wall grid and neighborhood grid, faster warp driver and floor field solver, `fork()`, parallel stepping with `worker_count`, and `iterate()` without the GIL. You wrote none of it. The project owner is away; what you find decides what is fixed before they look at it. Be critical: a review that only confirms is worthless, and so is one padded with nits.

Where
- Repository worktree /Users/kkratz/workspaces/jps/worktrees/rust-port, commit 1619b653a. The state before these changes: c85e141b2 (`git diff c85e141b2 1619b653a`, about 150 files; `git log --first-parent` gives an order). An earlier full review covered the state before; concentrate on what changed and what that does to the rest.
- RUST-PORT-DESIGN.md, RUST-PORT-LOG.md (from "After the port: improvements" on: goals, decisions D8 to D10, what was measured and checked), CONTRIBUTING.md.
- The C++ original: /Users/kkratz/workspaces/jps/worktrees/rust-port-cpp-ref, built in ../rust-port-cpp-ref-build (`PYTHONPATH=.../stage .venv/bin/python`).

Requirements the changes have to meet: results bit-identical to the C++ and independent of worker_count and of forks (logged deviations V* excepted); existing Python API, behaviour and tests unchanged, additions allowed; nothing slower on one thread; no new `unsafe`; readable for a small scientific team that knows C++ and Python better than Rust.

Rules
- Read-only towards the repository, its worktrees, the reference and its build. Work in your own copy below /private/tmp/claude-501/s/106087972728/scratchpad/review3 (`cp -Rc` without `target`), with its own CARGO_TARGET_DIR and venv (uv; packages as in /Users/kkratz/workspaces/jps/worktrees/rust-port-build/.venv). At most 4 build jobs, no long benchmarks: performance is being measured on this machine at the same time.
- Nothing is pushed or posted, no further agents, no system-wide installs.

Look for, in this order
1. Concurrency: python_bindings_jupedsim/{turns,shared_simulation,gil_share}.rs, libsimulator/src/workers.rs, tactical_decision_system.rs, `OnceLock`s in libfloorfield, captured log messages. Construct the nastiest interleavings you can think of, also with user code at unexpected places (callbacks, `__del__`, `__deepcopy__`, garbage collection, signals, exceptions, generators, weakref callbacks, interpreter shutdown, process fork, close() during iterate, simulations used from each other's callbacks), and run them against a build. Deadlock, crash, lost or doubled errors, a simulation left unusable.
2. Bit identity: anything that could make results depend on timing, worker count, fork, order of hash maps, addresses, ids, earlier simulations in the process, platform. Solver shortcut, kept path trees (does a tree give the same answer whatever was asked before?), grid update by moved agents, `!lost` mark in geometry_vectors, tolerances of check_parity.py.
3. `fork()`: anything not copied, shared by mistake, or different after the fork.
4. API and docs: new parameters, errors, docstrings, stubs, user guide: true, complete, understandable; behaviour changes for existing users that nobody mentioned.
5. Design: was anything made more complicated than it is worth? What would you simplify or take out again (say it plainly, with what would be lost)? Is the guide "How to add an operational model" right: follow it with a small model.
6. Tests: what of the new behaviour is untested, or tested in a way that cannot fail?

Verify findings before you report them, with a script or the exact code path; mark what you could not confirm.

Report in concise, plain English: verdict; findings by severity with file:line, how it shows, suggested fix; what you checked and found right (one line each, run or only read); what you did not cover.
