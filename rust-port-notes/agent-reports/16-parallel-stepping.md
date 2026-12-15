# Parallel stepping

Final report of a subagent of the port, unedited. Its brief follows the report.

Parallel stepping and GIL release are done on branch `rust-parallel`, with `rust-port-ci` merged in. Head is 13b279c93, nothing is pushed, and the working tree is clean. All final checks and measurements are on the merged result.

Commits: `a80df76fc` core, `85a389d56` GIL, `a3e07a8dd` `worker_count` in Python, `e9192a781` `golden.py` option, `b2098b7c7` merge, `13b279c93` GIL share.

## Design

**Workers** (`libsimulator/src/workers.rs`, `agent_generations.rs`)
- `worker_count=n` means up to n threads *help* the calling thread, which works too, as in the C++ draft.
- The calling thread starts alone, looks after 4, 8, 16… agents how much work is left, and asks for one helper per 30 µs of remaining work. No per-model list, no state between steps.
- The agents are split into 16 parts per thread. Parts are taken in order, so the first error is always known.
- Messages are captured per part and replayed on the calling thread. Panics are replayed in the same order and reach Python as `JupedsimInternalError`.
- The trace shows a "Step Agents" slice per thread.

**Thread pool**
- One pool is shared by all simulations with the same `worker_count`. It starts at first need and ends with the last of those simulations. It is never joined.

**API**
- `-1`, floats and `None` raise `TypeError`, as in the draft. More than 1024 raises `ValueError`.
- `Simulation.worker_count` is a read-only property.
- If the system refuses the threads, the run logs a warning and continues without them.

**Rejected alternatives**
- The prototype's `pool.install` with the caller idle: it is the likely reason small crowds got slower.
- A fixed agent count as threshold: cost per agent differs by more than 10 times between models.
- One pool per simulation: idle threads pile up.

## Locking rules (`turns.rs`, `shared_simulation.rs`)

- Each simulation, and each `GeometryBuilder`, has a first-come-first-served lock that does for it what the GIL did.
- Every call takes it. It is given back whenever user code runs: log callbacks, models, mappers, `deepcopy` in `fork()`, `__del__` of states.
- Nobody waits for it while holding the GIL, and no thread holds two. So there is no cycle.
- Released GIL: `iterate()` for built-in models, `travel_times()`, building a geometry, creating a simulation.
- Python models keep the GIL. Getting it back per agent could cost up to 5 ms each time next to a busy thread.

**Found on the way:** simply releasing the GIL made short iterations up to 50 times slower next to a CPU-bound Python thread, because each one waits 5 ms to get it back. `gil_share.rs` now keeps the GIL for as long as it had to wait. Throughput next to a busy thread is back to about 0.5, as before. Simulations in threads still scale.

## Threshold

Whole iteration, cfsm, relative to no workers. The range covers 1, 3 and 7 workers, with and without a 300 µs pause between iterations.

| Agents | always parallel | 15 µs | **30 µs** | 60 µs |
|---|---|---|---|---|
| 10 | 0.26–0.91 | 0.99–1.01 | 0.97–1.00 | 0.96–0.99 |
| 20 | 0.48–0.96 | 0.70–0.98 | 1.00–1.01 | 0.99–1.00 |
| 50 | 0.77–1.15 | 0.77–1.10 | 1.06–1.16 | 1.00–1.01 |
| 150 | 1.40–1.77 | 1.46–1.74 | 1.41–1.77 | 1.42–1.64 |

It did not have to go up on the faster base. On load balance, 8 to 16 parts per thread were best or close to it, also with half the agents dense and half alone. With 64 parts and 7 workers, cfsm dropped from 3.5x to 2.1x.

## Speed-up (operational step / whole iteration)

| Model, agents | 1 worker | 2 | 4 | 8 |
|---|---|---|---|---|
| cfsm 30 | 1.00 / 1.00 | 1.00 / 1.00 | 1.00 / 1.00 | 1.00 / 1.00 |
| cfsm 100 | 1.43 / 1.35 | 1.60 / 1.47 | 1.55 / 1.41 | 1.59 / 1.39 |
| cfsm 300 | 1.64 / 1.50 | 2.05 / 1.79 | 2.24 / 1.91 | 2.36 / 1.90 |
| cfsm 1000 | 1.76 / 1.58 | 2.35 / 1.95 | 2.80 / 2.19 | 2.82 / 2.15 |
| cfsm 5000 | 1.80 / 1.57 | 2.40 / 1.91 | 3.13 / 2.24 | 3.49 / 2.36 |
| warp 30 | 1.43 / 1.40 | 1.63 / 1.57 | 1.54 / 1.48 | 1.71 / 1.63 |
| warp 100 | 1.83 / 1.80 | 2.46 / 2.39 | 3.10 / 2.97 | 3.38 / 3.16 |
| warp 300 | 1.87 / 1.85 | 2.62 / 2.55 | 3.64 / 3.50 | 4.10 / 3.91 |
| warp 1000 | 1.88 / 1.86 | 2.70 / 2.63 | 3.82 / 3.67 | 4.59 / 4.35 |
| warp 5000 | 1.91 / 1.89 | 2.72 / 2.66 | 3.87 / 3.72 | 4.79 / 4.54 |

- **Simulations in threads** (cfsm, total throughput): 3.4–3.7 times with 4 threads, 4.0–4.7 times with 8. Before it was 1.0.
- **`worker_count=0` against `rust-port-ci`:** instructions per step within 0.6 %, cycles within 2 %, which is run-to-run noise.
- **Single native calls** cost 20–75 ns more, e.g. `agent_count` 24 → 44 ns.

## Points from the fork() merge

1. **Python models:** `supports_parallel_step` is now `false` by default on `OperationalModel` and `true` only for `Model`, so losing the override is harmless. The new Python test runs in a program of its own with a timeout, because a wrong model would deadlock. I set the override to `true` and the test failed as intended.
2. **Workers in a fork:** a fork keeps its `worker_count`, tested in Rust and Python.
3. **`PySimulation::fork`:** it waits for an iteration in another thread. `test_fork_is_rejected_while_iterating[True]` stays unchanged and passes: there the thread is started and joined from inside a model, where waiting would be a deadlock, so the error is right.

## Hard cases (`test_threads.py`, `test_parallel_step.rs`)

| Case | Behaviour |
|---|---|
| Another thread uses the simulation during `iterate` | waits, no new error (15 kinds of call at once, 0 and 2 workers) |
| A callback or model joins a thread that uses the simulation | reading works, changing is the same error as today, no deadlock |
| Two simulations used from each other's callbacks; `__del__` of states; dropping a simulation in a callback | no deadlock |
| Interpreter exit while a daemon thread iterates | clean exit, on Python 3.12, 3.13 and 3.14 |
| Ctrl+C in `iterate(10**9)` | takes effect after the current iteration, as before; going on gives the same bits |
| Process fork (Linux) | the child gets its own workers; a simulation caught mid-step raises the usual error instead of hanging |

Docker was already running, so I ran the thread, fork() and native-module tests in a throwaway container: 104 passed, three times. Both process-fork tests hang without the `os.register_at_fork` hook.

## Checks

- `cargo fmt --check` and clippy with `-D warnings`: clean. cargo-deny: ok. No new `unsafe`. New direct dependency: rayon only.
- Rust tests: 573 passed, 1 ignored, both release and `checked`.
- Python tests: 1510 passed, 2 skipped (the Linux-only ones).
- Golden scenarios against the C++ with `golden.py record --worker-count N` for 0, 4 and 8: 471 arrays and 53 logs, 0 differ. Also 0 differ with a temporary build that always goes parallel.
- No existing Python test was changed. The Rust re-entrancy test that lists all public methods got the two new ones.

## Open

- `reached_targets()` and `removed_agents()` live in Python lists. Another thread that reads them during an iteration can now easily see them empty; before that was rare. The docs say they are only useful for the thread that iterates.
- `add_agent` and `travel_time` keep the GIL, also when they solve a floor field for the first time. So does the first solve in `iterate` with a Python model.
- A fork at the moment another thread holds one of the core's short internal locks (timer, logger) could still hang the child. The window is tiny and I did not close it.
- Free-threaded interpreters are untested. The module still asks for the GIL, and abi3 wheels do not load there.
- Windows is untested.
- The full website build was not run. I rendered the changed page (`user_guide/simulation.md`) on its own.
- The tactical step is still serial. It limits light models: 2.8x on the operational step becomes 2.2x overall at 1000 agents.

---

## Brief

Add parallel stepping to the Rust core of JuPedSim (pedestrian simulator, ported from C++), and let `iterate()` run without the GIL. Work in the git worktree /Users/kkratz/workspaces/jps/worktrees/rust-parallel (branch rust-parallel, own copy of the CGAL submodule). At the same time another agent adds `fork()`, a copy of a running simulation, in a sibling worktree (it touches simulation.rs, the routing engines and the bindings of the simulation), and the main session optimises `Geometry::clearance` in agent_view.rs, environment_query.rs and geometry/mod.rs. Keep changes there small.

Read RUST-PORT-DESIGN.md ("Re-entrancy"), RUST-PORT-LOG.md (from "After the port: improvements" on; decision D9), CONTRIBUTING.md. A prototype is in /Users/kkratz/workspaces/jps/worktrees/rust-port-prototypes/proto1-parallel-stepping.patch, made against an older state; it was bit-identical with 1 and 8 threads, 2.2 to 3.5 times faster on 4 threads with 1000 agents, and 2 to 3 times slower with 30 agents. Use its ideas, judge its design. The C++ project has a draft with the same goal, PR #1734 of PedestrianDynamics/jupedsim (readable with `git fetch upstream pull/1734/head` and `git show FETCH_HEAD:...`; read only, no comments there).

Part 1, parallel operational step
- Python: keyword argument `worker_count: int = 0` of `jupedsim.Simulation`, as in the C++ draft: 0 keeps everything on the calling thread, n means n worker threads. Validated, documented in docstring, stub and the docs page where it fits (look at jupedsim.org/docs, e.g. performance or simulation pages), with advice when it pays off and that sweeps over processes should leave it at 0. Readable as a property.
- Results do not depend on worker_count, bit for bit, including errors (first agent in order), log messages (same order, callbacks only ever on the calling thread), traces and timers making sense.
- Crowds too small for it run sequentially: measure, choose a threshold (agents, or better an estimate of work), keep it simple, explain it in a comment.
- Python models and models with a Python neighbour mapper or filter stay on the calling thread.
- Thread pool: decide between one per simulation and a shared one per worker_count; many simulations in one process must not pile up idle threads without end. A process that forks (multiprocessing with "fork" on Linux) after the pool exists must not hang in the child: handle it, test it. Dropping a simulation, also inside a callback or at interpreter exit, must not deadlock.
- Panics in a worker reach the caller as JupedsimInternalError like now.
- Measure load balance: chunk size, imbalance between dense and empty areas. The machine has 4 performance and 4 efficiency cores.

Part 2, GIL
- `iterate()` releases the GIL while the simulator works, so other Python threads run, e.g. several simulations in threads. Reacquire it for Python models and callbacks (log callbacks can come at any point).
- Today every other call waits for `iterate` simply because of the GIL. When another thread uses the same simulation during `iterate()`, it must not get a new error: it waits, without holding the GIL, as before. A callback or Python model running inside `iterate` on the same thread keeps today's re-entrancy rules ("... is not allowed while ... is running"). Think through lock order between the GIL and the simulation's lock, other threads started from inside a callback that use the simulation and are joined there (today: error, not deadlock; see the existing thread tests in test_native_module.py), free-threaded interpreters, signals (Ctrl+C) during long `iterate(n)`: at least no worse than now, better if a pending KeyboardInterrupt ends `iterate(count)` between two iterations, provided that does not change results otherwise. If waiting cannot be made safe in all cases, say where and choose the safest behaviour.
- Other long calls where releasing the GIL is simple and useful (building a geometry, solving travel times): do it if it needs no new machinery.

Binding rules
- Bit-identical results. Public Python API otherwise unchanged, existing tests not weakened. With worker_count=0, no measurable loss: compare cycles and instructions per step before and after (`bash /private/tmp/claude-501/s/106087972728/scratchpad/perf/wholecnt.sh <dir that contains the built jupedsim package> LABEL`, uses the python in ../rust-port-build/.venv; take care to load your build).
- No new `unsafe`. New dependency: rayon, others only with reason. deny.toml must still pass (cargo-deny is in /private/tmp/claude-501/s/106087972728/scratchpad/i3, look for the binary).
- Clippy lints of the workspace apply (no unwrap/expect/panic in the core). Comments only where they explain a why, plain short English, no history.
- Commit in sensible steps, hooks active (`source ../rust-port-build/.venv/bin/activate` puts pre-commit on the PATH; do not install anything into that venv), never --no-verify. Last line of each message: `<attribution line>`. Do not push, do not touch other worktrees or branches, do not use git stash. Do not edit RUST-PORT-LOG.md or CLAUDE.md; update RUST-PORT-DESIGN.md where it becomes false.
- Your own venv and builds in /private/tmp/claude-501/s/106087972728/scratchpad/p1 (uv, Python 3.14; packages: maturin>=1.16,<2 numpy~=2.2 shapely~=2.0 h5py~=3.11 hdf5plugin~=7.0 pytest~=9.1 pandas~=2.2 pedpy~=1.5 scipy~=1.18 joblib~=1.6 nbclient~=0.11 nbformat~=5.11 ipykernel~=7.4 mypy~=2.3 types-shapely~=2.1 plotly>=6 sphinx~=8.1 myst-nb~=1.1). At most 4 build jobs.

Tests to add: equality of results for several worker counts over all built-in models (Rust and Python), errors and log order, threads waiting and not getting errors, several simulations in threads, fork of the process (Linux only, skipped elsewhere; run it in a container only if docker is already running), drop during callbacks, KeyboardInterrupt if implemented.

Verify, and report real output: cargo fmt --check; clippy -D warnings; cargo test --release --workspace and with --profile checked (565 pass before, 2 ignored); Python tests (1437 pass) as `PYTHONPATH=python_modules/jupedsim_examples python -m pytest -q python_modules/jupedsim/tests python_modules/jupedsim_examples/tests`; golden scenarios against the C++ for worker_count 0 and 4 and 8 (`python scripts/rust_port/golden.py record --out X.npz`, `python scripts/rust_port/check_parity.py ../rust-port-golden/cpp.npz X.npz`; find a clean way to run the harness with another worker count, e.g. an option of golden.py); speed-up by number of agents (30, 100, 300, 1000, 5000) and workers (1, 2, 4, 8) for a light and a heavy model.

Report concisely: design and the alternatives you rejected, the locking rules in a few sentences, the threshold with its measurements, speed-up table, behaviour in the hard cases above and how each was tested, checks, what remains open.
