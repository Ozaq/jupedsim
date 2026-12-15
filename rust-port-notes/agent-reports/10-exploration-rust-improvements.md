# Exploration rust improvements

Final report of a subagent of the port, unedited. Its brief follows the report.

# Which Rust capabilities the JuPedSim port can still capitalise on

No correctness bug turned up. The port already uses Rust well in many places, so the list of real gains is short. Three ideas were prototyped in my own copy; two keep every test and the C++ parity, and the third (stub generation) is a useful negative result.

Everything is under `/private/tmp/claude-501/s/106087972728/scratchpad/improve` (about 7 GB, mostly four build directories). The scratchpad can be cleared by a reboot, so copy the three patch files if you want to keep them. Nothing was edited, built or committed in the repository, its worktrees, the reference or its build.

## 1. The capabilities with the greatest gain

**1. `Send`/`Sync` plus the existing double buffer: step agents on several cores and release the GIL (prototyped, bit-identical).**
- The design already has what makes this safe: `trait OperationalModel: Send + Sync`, a model that reads only the current generation and writes only its own slot in the next, random streams stored per agent, and an immutable `Arc<Geometry>`.
- The compiler accepted the parallel loop on the first try, with no new `unsafe`.
- On 4 threads the seven `large.*` golden scenarios (1,100 agents) ran 1.8 to 2.6 times faster. The operational step is about 95% of `iterate` there.
- Releasing the GIL in `iterate` additionally lets several simulations run on Python threads in one process.
- Cost: a `rayon` dependency, about 140 lines, a threshold for small crowds, and two decisions (see prototype 1).

**2. A trait with an associated state type, and one table per state: a model written in one place (prototyped, bit-identical).**
- Today a model receives the enum of all states and downcasts it; there are 36 such downcasts in the built-in models.
- The fields of a state are repeated in five places: Rust struct with `Default`, hand-written `Display`, binding docs, binding signature string, and the hand-written `.pyi`.
- With `trait Model { type State; ... }` and a blanket `impl OperationalModel`, model code only sees its own state type. A `model_state!` table collapses struct, defaults and printed names into one list.
- The bindings had already built the same abstraction locally (`BuiltInState`); it disappears.

**3. Enums and `Option` instead of sentinel ids and parallel fields (not prototyped).**
- `GenericAgent` keeps `route_id`, `stage_id` (both `INVALID = 0` off a route) and `current_target`, which must agree. `strategical_desicion_system.rs` has a runtime error "has neither a route nor a location to go to" for the combination that must not occur.
- One enum (steered to a location, or on a route with route, stage and destination) makes that state unrepresentable. It replaces 15 `INVALID` comparisons in 6 files.
- The Python side already shows `None` (`python_bindings_jupedsim/agent.rs`), so no API change.
- Same family: 80 parameters are plain `region: usize` / `dest: usize`, and 20 functions take two adjacent `usize`. Newtypes turn a swapped argument into a compile error.

**4. `Clone` and later serde on state that is already plain data: snapshot, fork, restart (not prototyped).**
- Agents, stages, routes, the neighbourhood grid and the clock are already `Clone`, and the random streams live in the agent state.
- A `Simulation::fork()` for built-in models is days of work, not weeks. It gives checkpoints, what-if branches from a common state and reproducible bug reports, which the C++ design made impractical.
- Missing today: `Clone` on the routing engines and on `Box<dyn OperationalModel>`, and an answer for Python models and the process-wide id counters.

**5. Cheap tooling that matches promises the project already makes.**
- A checked test profile (optimised, with overflow checks and debug assertions) costs an hour of CI setup. I ran it: 538 pass.
- `#![forbid(unsafe_code)]` in `libsimulator` and `libfloorfield` costs two lines; both have zero `unsafe` today.
- Property tests fit "parallel equals sequential stepping" and "no input crashes the geometry builder".
- A thread sanitizer run should come before parallel stepping ships, because the one `unsafe impl Sync` (the CGAL surface in `libcgal/src/surface.rs`) then carries more weight.

## 2. Full table

"Ran" means I executed it in my copy; "read" means inferred from the code or documentation.

| # | Capability | Where | Gain | Effort | Risk | Blocked by | Decision needed | Basis |
|---|---|---|---|---|---|---|---|---|
| 1 | Data-parallel stepping (rayon) | `libsimulator/src/operational_decision_system.rs`, `agent_generations.rs` | 1.8–2.6x on 4 threads at 1,100 agents (rough) | 2–4 days to finish | 2.3–3.4x slower at 30 agents without a threshold; thread-bound models must opt out | nothing | Yes: a `threads` setting is an API addition; default value | ran |
| 2 | Release the GIL in `iterate` | `python_bindings_jupedsim/simulation.rs` | 4 simulations on 4 Python threads 2.6–3.3x faster than one after another (rough) | hours | Another Python thread using the same simulation mid-step would get the existing "in use" `SimulationError` instead of waiting (read, not tested) | nothing | Yes: behaviour for multi-threaded users | ran |
| 3 | Free-threaded Python | `#[pymodule(gil_used = true)]` in `python_bindings_jupedsim/lib.rs`; all 31 classes are already `frozen` | little beyond row 2 | days | process-global logger and trace state | `abi3` wheels do not cover free-threaded builds before Python 3.15 | later | read |
| 4 | Lazy floor-field solve behind `OnceLock`, so queries take `&self` | `libfloorfield/src/multi_region.rs` (`direction(&mut self, ..)`) | parallel tactical step (only 3–5% of `iterate` in my runs); destinations solved in parallel at first use | 2–3 days | low | needs measurement first | no | read |
| 5 | Typed model trait with associated state type | `libsimulator/src/operational_models/*`, bindings' `BuiltInState` | no downcasts in model code; a wrong state type can only arise for a neighbour | 1 day for the other 5 models | none found | nothing | no | ran |
| 6 | State table (`macro_rules`) | the 7 `*_state.rs` files | fields, defaults and printed names in one list; about 50 lines become 16 per state | half a day | printed order becomes table order | nothing | no | ran |
| 7 | The same table driving the Python class and stub | `state_class!`, `pyjupedsim.pyi` | removes the remaining repeats per field | about a week | — | PyO3 wants a literal `text_signature`; construction imitates pybind11 (`__new__(*args, **kwargs)` plus `__init__`) | Yes: may the bindings drop exact pybind11 behaviour | read |
| 8 | Stub generation by PyO3 introspection | whole binding crate | would replace 2,158 hand-written lines | 1–2 weeks to reach parity | marked "in active development" in PyO3 0.30 | own conversion layer carries no type hints; the `numpy` crate has none | Yes, same as row 7 | ran: not ready |
| 9 | Journey enum and `Option` ids instead of sentinels | `generic_agent.rs`, `simulation.rs`, `strategical_desicion_system.rs`, `agent_removal_system.rs`, `route.rs` | invalid combinations unrepresentable; forgotten checks become compile errors | 1 day | low | nothing | no | read |
| 10 | Newtypes for region and destination indices | `libfloorfield`, `libsimulator` (80 parameters) | swapped arguments no longer compile | 1–2 days, mechanical | none at run time | nothing | no | read |
| 11 | Snapshot and fork | `simulation.rs` | checkpoints, what-if branches, reproducible reports | 3–5 days for in-process fork; 1–2 weeks with serde | Python models cannot be serialised | routing engines and the boxed model are not `Clone`; id counters | Yes: API addition | read |
| 12 | Id counters per simulation | `unique_id.rs` | independent simulations in one process (the golden harness starts a process per scenario for this reason) | 1–2 days | ids change when a process holds more than one simulation | — | Yes: visible ids | read |
| 13 | Checked test profile | CI | finds overflow and assertion failures the release test run hides | 1 hour | none; 538 pass today | nothing | no | ran |
| 14 | Property tests (proptest) | parallel vs sequential stepping; neighbourhood grid vs brute force; `FmtDouble` round trip; geometry builder input | generated input behind the "never a crash" promise | 2–3 days | none | — | no | read |
| 15 | Thread sanitizer | `unsafe impl Sync for Surface` in `libcgal/src/surface.rs` | evidence for the one unsafe claim row 1 leans on | 1 day | — | only the stable toolchain is installed; needs instrumented C++ | no | read |
| 16 | `#![forbid(unsafe_code)]` | `libsimulator/src/lib.rs`, `libfloorfield/src/lib.rs` | compiler keeps what is true today | minutes | none | — | no | ran (count of `unsafe` is 0) |
| 17 | cargo-deny / cargo-audit | CI | licence and advisory check | 1 hour | — | — | no | read |
| 18 | Doc-tested "how to add a model" example | `operational_models/mod.rs` | instructions that cannot go stale | half a day | — | row 5 | no | read |

## 3. Prototypes

All timings are rough: the machine is shared and its load average moved between 5 and 29 during my runs.

### Prototype 1: parallel stepping and GIL release

Patch: `/private/tmp/claude-501/s/106087972728/scratchpad/improve/proto1-parallel-stepping.patch` (11 files, +272/−5; 142 lines are production code in 7 files, the rest is `Cargo.lock` and tests).

What it does:
- `AgentGenerations::par_compute_next` runs the per-agent closure on a rayon pool.
- Log messages are captured per agent and replayed in agent order on the calling thread; the first error in agent order wins.
- A new trait method `steps_in_parallel()` (default `true`) lets thread-bound models opt out; Python models return `false`.
- `iterate` in the bindings runs inside `py.detach`.
- The thread count is a prototype knob only, the environment variable `JUPEDSIM_THREADS`. The real form would be a setting of the simulation.

Before and after, in `operational_decision_system.rs`:
```rust
// before
agents.compute_next(next, |current, next| { /* model, then move on surface */ })

// after
let step_agent = |current: &GenericAgent, next: &mut GenericAgent| { /* unchanged body */ };
match threads::pool() {
    Some(pool) if model.steps_in_parallel() => agents.par_compute_next(pool, next, step_agent),
    _ => agents.compute_next(next, step_agent),
}
```

Results:

| Check | 1 thread | 4 threads |
|---|---|---|
| `cargo test --release --workspace` | 539 pass (538 plus one new test) | 539 pass |
| Python tests | 1437 pass | 1437 pass |
| `check_parity.py` against `cpp.npz`, all 53 scenarios | 471 arrays and 53 logs compared, 0 differ | 0 differ |

The script accounts for the deviations documented in the port log. The recordings are in `/private/tmp/claude-501/s/106087972728/scratchpad/improve/golden/` (`p1_seq.npz`, `p1_par4.npz`).

Timings:
- **Large crowds** (seven `large.*` scenarios, 1,100 agents, 500 iterations, load about 5): 14.4 s in total on 1 thread, 6.7 s on 4; per scenario 1.8 to 2.6 times faster. In an earlier full recording under load 20–29 the same scenarios ranged from 1.7 times faster to 1.3 times slower.
- **Small crowds** (30 agents): 2.3 to 3.4 times slower on 4 threads, about 80 microseconds extra per step. A finished version needs an agent-count threshold; I did not tune one because it touches the hot loop being worked on separately.
- **Several simulations in one process** (4 simulations, each stepping sequentially, GIL released): 3.98 s one after another against 1.56 s on 4 Python threads for `cfsm_tordeux`; 6.01 s against 1.84 s for `gcfm`; identical positions.

Two findings on the way:
- An existing test (`an_error_of_the_log_callback_fails_the_step`) caught my first version running the log callback on a pool thread. Callbacks must come back on the calling thread.
- Two test models that count calls in thread-locals needed the opt-out.

Not verified: a panic inside a worker reaching the binding's `catch_unwind` (rayon documents that it does).

### Prototype 2: typed model trait and state table

Patch: `/private/tmp/claude-501/s/106087972728/scratchpad/improve/proto2-typed-model-and-state-table.patch` (16 files, +241/−160).

Line counts:
- The two converted models (social force, anticipation velocity) and their state files: +61/−133.
- Shared pieces, written once: +177.
- Bindings: +3/−26, because `BuiltInState` and two macro arguments per state go away.

Before and after, in `social_force_model.rs`:
```rust
// before
impl OperationalModel for SocialForceModel {
    fn model_type(&self) -> OperationalModelType { OperationalModelType::SocialForce }
    fn compute_next_state(&self, current: &OperationalModelState,
                          next: &mut OperationalModelState, step: &AgentStep<'_>) -> Result<Vector> {
        let current_state = current.social_force()?;
        ...
        next.social_force_mut()?.velocity = velocity;

// after
impl Model for SocialForceModel {
    type State = SocialForceModelState;
    fn next_state(&self, current_state: &State, next: &mut State, step: &AgentStep<'_>) -> Result<Vector> {
        ...
        next.velocity = velocity;
```

The state file shrinks from about 50 lines (struct, `Default`, `Display`) to this:
```rust
model_state! {
    pub struct SocialForceModelState, printed as "SFM" {
        velocity: Vector = Vector::ZERO, as "velocity";
        mass: f64 = 80.0, as "m";
        ...
    }
}
```

Results: `cargo test --release --workspace` 538 pass; Python tests 1437 pass; `check_parity.py` 0 differ (`golden/p2.npz`).

Limits:
- The printed order must equal the table order, so I reordered the fields of one struct.
- Validation ranges are not in the table, because their check order differs again and decides which message a user sees.
- The Python signature string and the stub still repeat the defaults (rows 7 and 8).

### Prototype 3: stub generation with PyO3 introspection (not ready)

Patch: `/private/tmp/claude-501/s/106087972728/scratchpad/improve/proto3-stub-generation.patch` (4 files, +65/−33). Generated stub: `/private/tmp/claude-501/s/106087972728/scratchpad/improve/stubs_inline/jupedsim/pyjupedsim.pyi`.

- With the module as it is (declared by a function), `maturin generate-stubs` produces a 2-line "incomplete" stub.
- After converting to an inline `#[pymodule] mod` with `#[pymodule_export]` (mechanical; the build still passes all 1437 Python tests, including `stubtest` against the hand-written stub), it produces 1,137 lines for the 25 classes and 7 functions I exported, with docstrings and return types.
- 80 places are `Incomplete` and every default is elided:

```python
# generated
def __init__(self, /, *, velocity=..., mass=..., desired_speed=..., ...) -> None: ...
def __new__(cls, /, *_args, **_kwargs) -> SocialForceModelState: ...
def add_agent(self, /, *, location: Location, route_id: Incomplete, first_target_id: Incomplete | None, state: Incomplete, name: Incomplete) -> int: ...

# hand-written
def __init__(self, *, velocity: tuple[float, float] = (0.0, 0.0),
             mass: typing.SupportsFloat | typing.SupportsIndex = 80.0, ...) -> None: ...
```

The gap comes from exactly the parts that imitate pybind11:
- the port's own conversion layer (`Arg<T>`, `from_py_with = argument`; 14 `Load` impls without type hints),
- construction through `__new__(*args, **kwargs)` plus `__init__`,
- defaults written as expressions.

The hand-written stub is already guarded by `stubtest` and a docstring-equality test, so I would keep it and revisit once PyO3 declares the feature stable.

### Small trial: checked test profile

`cargo test --release` for the three library crates with `CARGO_PROFILE_RELEASE_DEBUG_ASSERTIONS=true` and `CARGO_PROFILE_RELEASE_OVERFLOW_CHECKS=true` (no file changes): 538 pass, 79 s including the build.

## 4. What does not pay off here

- **Unit newtypes** (metres, seconds). The formulas were ported keeping operation order; wrapping every `f64` makes them harder for physicists to read and prevents no error that has occurred.
- **Typestate and const generics.** The Python boundary erases static types, and `Numbers<N>` in `conversion.rs` already uses const generics where it helps.
- **Rebuilding `Simulation` around `&mut self`.** The nine `AtomicRefCell` parts and the re-entrancy guard are the safe answer to Python models calling back during a step, with behaviour pinned by `test_reentrancy`. A single cell or `&mut` API would need `unsafe` or snapshots to reproduce it. Moving only the "closed" flag (30 `check_open` calls) to the binding is possible but small.
- **SIMD, fast-math, vectorised `exp`.** Not under bit identity.
- **Structure-of-arrays for agents.** I left the hot loops out as instructed. For reference, I measured `GenericAgent` at 304 bytes, of which the state enum is 128.
- **Miri and loom.** The core has no `unsafe` and no hand-written lock-free code; Miri cannot run the CGAL calls.
- **Replacing CGAL piece by piece.** The glue is small (about 770 lines of C++ over 8 topics), but surface shortest paths and exact visibility have no Rust equivalent, and a different triangulation changes results. It is an all-or-nothing project.
- **WebAssembly / Pyodide.** Blocked by the same C++.
- **Structured error variants.** Message texts are compared by tests and must stay; little gain.
- **A proc-macro derive crate.** `macro_rules` was enough for the state table.
- **PGO and criterion.** Not tried; the profile already uses fat LTO with one codegen unit, and the golden harness already records timings.

## 5. Looks improvable but should stay

- **The conversion layer `Load` / `Arg<T>` and `add_class`'s swap to `property` objects.** They pin accepted inputs and messages. They are also what blocks rows 7 and 8, so the lever is the open decision in the port log, not a refactoring.
- **`FmtDouble`.** Needed for identical message text.
- **The hand-written Perfetto writer** (`tracing.rs`). No dependency, tested, and its format is part of the comparison.
- **The logger returning `Result`.** A Python callback may raise.
- **Everything in the core being `pub`.** The 11,000 lines of tests live outside the crate as integration tests. The side effect is that the compiler cannot report dead code in the core.

## 6. Observations on the way

- My own new test was flaky at first because `AgentId::unique()` is a process-wide counter shared with tests running concurrently. This is a small exhibit for row 12.
- `AgentGenerations::take_next` uses `clone_from`, but the derived `Clone` does not reuse allocations. The `name: String` of a named agent is reallocated every step. Minor.

## 7. Not looked at, not run

- The neighbour loop and wall queries (excluded).
- Floor-field internals beyond entry points; `tracing.rs` and `timing.rs` beyond the head.
- The geometry and routing bindings in depth; the Python layers above the native module; docs; CI configuration; other platforms.
- No Miri, sanitizer, fuzzing or PGO runs: only the stable toolchain is installed and I installed nothing.
- No clippy run on the prototypes.
- No golden recording of the unmodified build; the sequential run of prototype 1 stands in for it.
- The seven-point outline of the first brief is covered only where it fits the narrowed question.

## 8. State of my directory

- `work` holds prototype 1 (branch `proto-parallel`), `work2` prototype 2, `work3` prototype 3; all are private git worktrees of a copy at d2717f322. The baseline is byte-identical to your tree for all 30 files the patches touch.
- The venv `/private/tmp/claude-501/s/106087972728/scratchpad/improve/.venv` currently has the prototype 1 build installed.
- Timing scripts: `/private/tmp/claude-501/s/106087972728/scratchpad/improve/bench/bench_par.py` and `/private/tmp/claude-501/s/106087972728/scratchpad/improve/bench/bench_threads.py`.
- In my copy only, the copied `pyjupedsim.abi3.so` was overwritten by my builds and the `.git` pointer of the CGAL submodule was removed.
- Towards your worktree I ran only reads: file comparisons and one `git rev-parse HEAD`.

## Decisions for the owner

1. A `threads` setting on the simulation, and its default (row 1).
2. Whether `iterate` may release the GIL (row 2).
3. Whether the bindings may drop exact pybind11 behaviour (rows 7 and 8).
4. Whether fork/snapshot is wanted as a feature (row 11).
5. Whether ids may become per simulation (row 12).

---

## Brief

Explore how to improve the Rust code of a port of the pedestrian simulator JuPedSim from C++ to Rust. The project owner asked for this. The result is a set of recommendations with evidence, not a finished change: they decide what is done. Do not look for bugs as your main task, somebody else reviews correctness at the same time; report any you stumble over.

Where
- The port: git worktree /Users/kkratz/workspaces/jps/worktrees/rust-port, commit d2717f322. Crates: libcgal (C++ glue over CGAL through cxx), libfloorfield (existed in Rust before), libsimulator (the core, about 12,900 lines plus 11,000 of tests), python_bindings_jupedsim (PyO3, about 5,000 lines). Python package: python_modules/jupedsim.
- The C++ original for comparison: /Users/kkratz/workspaces/jps/worktrees/rust-port-cpp-ref (built in ../rust-port-cpp-ref-build).
- RUST-PORT-DESIGN.md, RUST-PORT-LOG.md: goals, decisions with reasons, known deviations, figures.

Context
- The port deliberately kept the file structure and the order of the C++, so that it could be verified bit for bit and read by people who know the C++. That phase is over. The question now: what would good Rust look like here, which steps towards it are worth it, and which are not.
- The team is small and scientific: physicists and engineers who know C++ and Python, and add operational models. Readability for them and ease of adding a model count more than cleverness.
- Results must stay bit-identical and the public Python API (python_modules/jupedsim, its tests) unchanged. If a much better design needs a small API change or drops exact pybind11 behaviour, you may propose it, clearly marked as needing a decision.

Explore at least
1. Core design: ownership and borrowing in `Simulation` (AtomicRefCells, running flags, Mutexes), the module layout, the `Geometry`/`Location` relation, traits and enums for models and their states, error type, ids, newtypes for units, public versus crate-private surface.
2. What it takes to add an operational model today, step by step, and how that could become simpler (macro, trait with associated types, derive, registration in one place, shared code for stubs and Python classes).
3. The Python bindings: what is there only to imitate pybind11, and how much would go if it did not have to; generated versus hand-written stubs (e.g. what PyO3's own stub generation can do today); the conversion layer; macros.
4. libcgal: size and shape of the glue, alternatives in pure Rust for some of it (what would it take and risk, given the need for exact predicates and constructions), the build.
5. Hand-written infrastructure that a crate could replace (trace writer, number formatting, hashing, random numbers, timers) or that should stay; dependencies that could go.
6. Code level: idioms, repetition, long functions, overly clever spots, comments, test structure, lints worth turning on, documentation.
7. Longer-term options the Rust design opens up (e.g. parallel stepping with rayon, releasing the GIL, structure of arrays, free-threaded Python): feasibility, what blocks them today, rough effort. No implementation of these.

Try out what you recommend most strongly: make a small prototype in your own copy for the two to four ideas with the best ratio of benefit to effort, show that tests still pass and what the code looks like before and after. A prototype that fails is a useful result, report it.

Rules
- Read-only towards the repository, all its worktrees, the reference and its build: no edits, builds, commits, stashes or branch operations there. The git directory is shared with the owner's checkout.
- Work in your own copy below /private/tmp/claude-501/s/106087972728/scratchpad/improve (`cp -Rc` without `target`, at d2717f322), with its own CARGO_TARGET_DIR and Python venv (uv is available; /Users/kkratz/workspaces/jps/worktrees/rust-port-build/.venv shows the needed packages, do not modify it). Limit builds to `cargo -j4`.
- Micro-optimisation of the neighbour loop and of the wall queries is being worked on separately with measurements on this machine: do not run long benchmarks, and leave those two hot spots out.
- To check bit identity: `cargo test --release --workspace` (538 pass; the vector tests compare with recordings of the C++), the Python tests (`maturin develop --release` in your venv, then `PYTHONPATH=python_modules/jupedsim_examples python -m pytest -q python_modules/jupedsim/tests python_modules/jupedsim_examples/tests`, 1437 pass), and `python scripts/rust_port/golden.py record --out X.npz` followed by `python scripts/rust_port/check_parity.py /Users/kkratz/workspaces/jps/worktrees/rust-port-golden/cpp.npz X.npz`.
- Reading public documentation on the web (docs.rs, PyO3 guide, crate repositories) is fine; nothing about the project or its owner goes out. No system-wide installs, nothing pushed or posted, no further agents.

Report in concise, plain English:
- The three to five changes you would make first, and why.
- All recommendations in a table: what, benefit, effort (hours/days), risk, whether bit identity or API is affected, needs a decision yes/no. Ordered by value.
- For each prototype: what you tried, before/after excerpt, lines changed, test results, path of the diff (save diffs as patch files in your directory, applicable to d2717f322).
- What looks improvable but should stay as it is, with the reason.
- What you did not look at. Distinguish what you ran from what you infer.
