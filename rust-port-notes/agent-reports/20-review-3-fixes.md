# Review 3 fixes

Final report of a subagent of the port, unedited. Its brief follows the report.

All 12 findings are done: 8 commits on branch rust-fixes (a09714f7d..e565c24be), hooks active, not pushed, worktree clean. There is one extra fix I made on my own (marked below) and a few open points at the end.

## Per finding

**1. Deadlock on trace failure.** Code gets onto a worker thread only through `Help::work_together` in workers.rs. It captures everything logged there, `solve_together` included, and the calling thread hands it on afterwards. The tracer remembers a write failure and reports it with the next event of a thread that does not capture. In practice that is the end of the enclosing event in the same `iterate()`. At the latest, `disable` or `dump` reports it.
- Tests: two in Rust and one in Python (`test_workers_do_not_report_that_a_trace_cannot_be_written`). They fail with the old workers.rs, or with the capture taken out.

**2. Shared pool.** There is one pool per `worker_count`, and it helps one simulation at a time. Whoever finds it taken goes on alone and asks again after 4, 8, 16, … items.
- Test: `whoever_finds_the_workers_taken_works_alone` fails with the old version.
- Docs updated in workers.rs, the user guide, the `worker_count` docstring and the design doc.

**3. Duplicates in `reached_targets()`.** The bookkeeping moved to the binding (new file `python_bindings_jupedsim/records.rs`) and happens in the same turn as the iteration or the new agent.
- Test: `test_every_target_reached_is_reported_once` fails with the old build.
- Single-threaded behaviour is the same, with one difference. Two calls now return equal records, but no longer the identical record objects.

**4. `close()`.** It lets go of the model and the agents, also when their `__del__` uses the simulation. What a closed simulation answers is unchanged.
- Tests in Python and Rust; the Python one fails with the old build.
- Without `close()`, such a cycle is still never freed. This is documented in `close()` and `CustomOperationalModel`.

**5–7. Documentation.**
- The user guide has two new sections, "One simulation, several threads" and "Copies of the process".
- The docstrings of `fork()`, `iterate()` and `close()` are updated.
- The `fork()` override for subclasses has a test.
- The Sphinx docs build without warnings (notebooks not executed).

**8. Forcing the parallel path.** `pyjupedsim._leave_all_to_workers(True)` makes workers do all the work and the calling thread none. One test proves through the trace that the workers really did it. The tests that compare results and messages run both ways. The callback test with 3 agents now always forces it.

I broke the parallel path in six ways, and the thread tests failed each time:

| What I broke | Tests failing |
|---|---|
| Trace failure reported on the worker | 1 |
| Agents on workers log directly | 8, including the callback test with 2 workers |
| Messages in the wrong order | 6 |
| Workers never help | 1 |
| Items left out | 37 |
| Index off | 43 |

**9. `fork()` with workers.** `test_forks_go_on_with_workers_as_one_would_without` runs the original and three forks at the same time on the same workers. Each solves a floor field of its own.

**10. CI.** The job "parity" also records with `--worker-count 4` and checks it. I have not run the workflow itself.

**11. C++ vectors.** The generator now writes `!lost <right answer>`, and the Rust test checks that answer. The regenerated default file is identical, so it is not committed. In 12,000 cases there was one such line; it passes, and the test fails if I falsify it.

**12. Guide.** I commented the real binding `social_force_model.rs` part by part, and step 3 now points there. A test-only binding is not worth it: `ExampleModel` only exists in the simulator's own tests, so it would need a feature across crates. I followed steps 1–3 literally in a scratch copy, and the model worked.

## Measurements for finding 2

`couple.py`, simulation A while B solves its floor fields, both with 2 workers (two runs each):

| | Slowest iteration of A | Iterations of A |
|---|---|---|
| before | 154.7 / 154.8 ms | 1 / 1 |
| after | 5.6 / 5.6 ms | 28 / 29 |

A needs 2.1 ms per iteration with its workers and 5.2 ms without any.

Throughput of 4 simulations in 4 threads, iterations/s, median of 3 alternating runs:

| Agents | Workers 0 | Workers 2 | Workers 4 |
|---|---|---|---|
| 300 | 9106 → 9577 | 9151 → 9694 | 9822 → 10132 |
| 2500 | 651 → 624 | 665 → 718 | 794 → 773 |

The spread between runs is about 10 %, so only 2500 agents with 2 workers (+8 %) may be a real gain. Without workers, the instruction count is unchanged within 0.3 %.

## Checks on the final commit

- `cargo fmt --check` and clippy `-D warnings`: clean.
- `cargo test --workspace`: 587 passed, 0 failed, 1 ignored, with `--release` and with `--profile checked`.
- Python tests: 1538 passed, 2 skipped.
- Golden scenarios with 0, 4 and 8 workers: 471 arrays and 53 logs compared, 0 differ.

Reproduction scripts, before → after:

| Script | Before | After |
|---|---|---|
| `t1_trace_fail.py py` | hangs | no hang, always reported on the main thread |
| `scen.py owed_trace_fail` | hangs | no hang, always reported on the main thread |
| `reached.py` | 1558 duplicates | 0 |
| `reached_default.py` | 2332 duplicates | 0 |
| `leak.py`, model refers to its simulation, fork closed | not freed | freed |

- `fork2.py` behaves as before, which is now documented.
- I also ran `fork3.py`, `many.py`, `api2.py` and the other `scen.py` scenarios after the fix; nothing unexpected. I did not run `api.py` or `diff_run.py`.

## Different from the brief

- **Extra fix (commit 80846ed01):** the Rust grid missed a wall if a way is almost vertical, with a width below about 1e-307 m, because its slope overflows. The larger comparison for finding 11 showed it. It has a test, and the commit can be dropped on its own.
- `same_with_workers` in the Rust tests uses 2, 4 and 7 workers instead of 1, 3 and 8. Workers now help one caller at a time, so tests running in parallel must not share a number. Other tests still cover 1, 3 and 8.

## Open

- **Old bug, left as it is:** after an iteration that failed, an agent added at its target may be missing from `reached_targets()`. The C++ version does the same. You asked for unchanged single-threaded behaviour, so I did not touch it. The fix is small: reset `seen` in `Records` when an iteration fails.
- **Larger vector runs:** with 12,000 geometry cases, one `along` answer still differs (case 10243). Exact arithmetic says the Rust version is right and the C++ lost a wall there. The generator marks this only for `crosses`. CI compares 1000 cases and does not reach it.
- **Thread sanitizer:** I did not run it; CI does.
- RUST-PORT-LOG.md is untouched, as you asked.

---

## Brief

Fix the findings of a review of JuPedSim's Rust version (pedestrian simulator; core in Rust, PyO3 bindings). Work in the git worktree /Users/kkratz/workspaces/jps/worktrees/rust-fixes (branch rust-fixes, own copy of the CGAL submodule). The reviewer's reproduction scripts are in /private/tmp/claude-501/s/106087972728/scratchpad/fixes/repro (Python, to be run with a venv that has your build).

Read first: RUST-PORT-DESIGN.md, RUST-PORT-LOG.md (from "After the port: improvements" on), then libsimulator/src/{workers,tracing,logger,tactical_decision_system}.rs, python_bindings_jupedsim/{turns,shared_simulation,gil_share,simulation}.rs, python_modules/jupedsim/jupedsim/simulation.py.

Fix, with a test for each that fails before the fix
1. Deadlock: `tracing::event()` in `Workers::try_for_each_together` runs on worker threads outside of `logger::capture`. If the trace file cannot be written, it logs an error there, the Python error callback waits for the GIL, and the calling thread holds the GIL (Python model, or the "owed" branch of GilShare) and waits for the worker. Reproduction: `t1_trace_fail.py py`, `scen.py owed_trace_fail`. Make it impossible by design that a worker thread ever logs or calls back: the tracer remembers the failure and it is reported on a thread where that is allowed (the calling thread after the step, or disable/dump; decide, but the user must learn of it as reliably as now), and everything else that runs on workers is captured, `solve_together` included. Consider enforcing it: whoever logs on a worker outside of a capture gets a debug assertion or is captured anyway.
2. Simulations with the same worker_count share a pool, and `in_place_scope` waits for helper tasks that queue behind the work of other simulations: an iteration of 2 ms took 155 ms (`couple.py`). Decision: keep one shared pool per worker_count, but only one simulation uses it at a time: whoever finds it taken works alone on its own thread instead of queueing. So nobody waits for another simulation, and idle threads do not pile up. Update the docs in workers.rs and the user guide. Measure couple.py and the throughput of 4 simulations in 4 threads with worker_count 0, 2 and 4 before and after.
3. `reached_targets()` gives duplicates if another thread calls `add_agent` while one iterates (`reached.py`): the bookkeeping in simulation.py (`_native_reached_seen`, `_reached_targets`, likewise removals) happens outside of the simulation's turn. Do it under the turn, e.g. in the binding. Behaviour for single-threaded use stays exactly the same.
4. `close()` should let go of a Python model and the states of its agents, so that a model that refers to its simulation does not keep both alive forever (`leak.py`), if that is possible without changing what a closed simulation answers. If not, document it.

Document (user guide, docstrings, stub where they match)
5. With a custom model other threads can get "... is not allowed while ... is running", because the turn is given back while Python code of the model runs, also during the deepcopy of `fork()` (`fork2.py`). The docstring of `fork()` says "when called by a model", which is too narrow.
6. `fork()` of a subclass of `Simulation` does not copy attributes that the subclass added; it can override `fork()`.
7. After `os.fork()` a simulation that another thread was iterating cannot be used in the child.

Tests and CI
8. `test_a_log_callback_can_wait_for_a_thread_that_uses_the_simulation[2]` uses 3 agents, so workers never run. And whether the parallel path runs at all depends on timing. Add a way for tests to force it (e.g. an environment variable read once, or a function of the native module with a leading underscore; not part of the public API), use it in the thread tests, and check that the tests then fail if the parallel path is broken.
9. A test that combines `fork()` with workers in Python.
10. .github/workflows/rust-port.yml, job "parity": record the Rust build a second time with `--worker-count 4` and check it, too.
11. scripts/rust_port/geometry_vectors.cpp writes `!lost` where the C++ grid misses a wall (C10, C17); let it write the true answer (it knows it) in a form that the Rust test checks, and that still shows that the C++ said otherwise. Regenerate libsimulator/tests/data/geometry_vectors.txt only if it changes.
12. The guide "How to add an operational model" in CONTRIBUTING.md: step 3 says "copy social_force_model.rs and adapt it" for the Python side. Make it easier to follow: the reviewer suggests a commented binding for the example model. Find the simplest form that cannot go stale (e.g. commenting the existing small binding well, or a test-only binding), and judge whether it is worth it.

Binding rules
- Results bit-identical to the C++ and independent of worker_count. Existing Python API and tests unchanged otherwise, tests not weakened. No new `unsafe`, no new dependencies. Nothing slower without workers.
- Simple code; clippy lints of the workspace apply (no unwrap/expect/panic in the core). Comments only where they explain a why, plain short English, no history.
- Commit in sensible steps, hooks active (`source ../rust-port-build/.venv/bin/activate` puts pre-commit on the PATH; do not install anything into that venv), never --no-verify. Last line of each message: `<attribution line>`. Do not push, do not touch other worktrees or branches, do not use git stash. Do not edit RUST-PORT-LOG.md or CLAUDE.md; update RUST-PORT-DESIGN.md where it becomes false.
- Your own venv and builds in /private/tmp/claude-501/s/106087972728/scratchpad/fixes (uv, Python 3.14; packages: maturin>=1.16,<2 numpy~=2.2 shapely~=2.0 h5py~=3.11 hdf5plugin~=7.0 pytest~=9.1 pandas~=2.2 pedpy~=1.5 scipy~=1.18 joblib~=1.6 nbclient~=0.11 nbformat~=5.11 ipykernel~=7.4 mypy~=2.3 types-shapely~=2.1 plotly>=6 sphinx~=8.1 myst-nb~=1.1).

Verify, and report real output: all reproduction scripts before and after; cargo fmt --check; clippy -D warnings; cargo test --release --workspace and --profile checked (582 pass before, 1 ignored); Python tests (1510 pass, 2 skipped) as `PYTHONPATH=python_modules/jupedsim_examples python -m pytest -q python_modules/jupedsim/tests python_modules/jupedsim_examples/tests`; golden scenarios with 0, 4 and 8 workers (`python scripts/rust_port/golden.py record --worker-count N --out X.npz`, `python scripts/rust_port/check_parity.py ../rust-port-golden/cpp.npz X.npz`: 0 differ).

Report concisely: per finding what you did and how it is tested, measurements for 2, checks, what you decided differently from this brief and why, what remains open.
