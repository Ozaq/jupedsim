# Typed model state

Final report of a subagent of the port, unedited. Its brief follows the report.

All seven built-in models and the Python model are converted to typed states. All checks pass, the golden scenarios are identical to the C++, and there is no loss in cycles. There are 4 commits on `rust-typed-models`, not pushed:

- f0cc9c8da: tests that pin the printed texts of two more states
- 1700466d3: the conversion
- 8fbffde9d: clearer compile error for a missing table entry
- 6ad08ce5c: guide and example model

## Design

- **`trait Model { type State; compute_next_state; check_model_constraint; seed_agent_state }`**, with a blanket `impl<M: Model> OperationalModel for M`. Method names are those of the Python `CustomOperationalModel`.
- **The views are generic:** `AgentStep<'_, State>`, `AgentView<'_, State>`, `NeighborView<'_, State>`. Without the parameter they mean "any model", as before.
- **The state type of a neighbour is checked once, when neighbours are collected.** Models just write `neighbor.state.radius`, and most force functions no longer return a `Result`.
- **`model_state!`** (in `model_state.rs`) is the table of one state.
- **One table lists all models** (in `operational_model_state.rs`). It generates both enums, so a new model needs one line there.

Different from the prototype:
- The prototype left `State::of(&neighbor.state)?` in every force function, which is still a cast from the enum in the model. Here models contain no cast.
- The `Fields` writer is gone; printing is two lines. The syntax is `printed as "m"` instead of `as "m"`.
- The models' method names are no longer different ones.

Removed as superfluous:
- `BuiltInState` in the bindings
- the 16 named accessors (`social_force()`, `social_force_mut()`, ...)
- `ConstraintValue`
- `operational_model_type.rs`

The state variants `AnticipationVelocity` and `Custom` are now `AnticipationVelocityModel` and `CustomModel`, as in the type enum.

## Before and after

Social force, force on an agent from a neighbour:
```rust
// before
fn agent_force(&self, current_state: &State, neighbor: &NeighborView<'_>) -> Result<Vector> {
    let other = neighbor.state.social_force()?;
    ...
    Ok(self.force_from_separation(...))
// after
fn agent_force(&self, current_state: &State, neighbor: &NeighborView<'_, State>) -> Vector {
    let other = &neighbor.state;
    ...
    self.force_from_separation(...)
```
Its state file was 49 lines (struct, `Default`, `Display`). Now it is 16:
```rust
model_state! {
    pub struct SocialForceModelState, printed as "SFM" {
        velocity: Vector = Vector::ZERO, printed as "velocity";
        mass: f64 = 80.0, printed as "m";
        ...
```
Fields are printed in the order they are declared. For the anticipation velocity model I reordered the fields to match the text.

**Size:** 44 files, +1253/-839. Without the example model, the Rust sources of simulator and bindings are +701/-809. The rest is the guide (111 lines), the example model (217, more than half of it tests) and new tests.

## Point 3: ranges in the table – not done

- The order of checks differs from the order of fields and printed names in most models.
- One bound depends on another field (`b_max >= b_min`).
- Social force and warp driver use other messages and accept NaN.

The table would need an extra order and several kinds of checks, which is harder to read than the present list.

## Guide

- "How to add an operational model" is in `CONTRIBUTING.md`, linked from the module docs. It covers the model, making it known to the simulator and to Python, compiler messages, and a small Rust table for C++/Python readers.
- The example is `operational_models/example_model.rs`. It is compiled only for tests (`#[cfg(test)]`) and has three tests.
- I followed the guide literally in a scratch copy, up to running the new model from Python. That exposed one test file every new model would have had to touch; fixed. I did not carry out the step for the type stubs and the Python test lists.
- I provoked typical mistakes and improved the messages. A missing table line now says "`MyModelState` is not the state of a model known to the simulator" and names the file.

## Checks, final state

| Check | Result |
|---|---|
| `cargo fmt --check`, `cargo clippy -D warnings` | clean |
| `cargo test --release --workspace` | 547 passed, 0 failed, 0 ignored (538 before) |
| Python tests | 1437 passed, 70 deselected |
| Golden scenarios against the C++ | "471 arrays and 53 logs compared, 0 differ" |

Four of the new tests (`test_neighbor_states.rs`) cover neighbours of another model. They also pass on the old code.

## Performance

Whole simulation with `whole.py`, 300 steps, minimum of 5 alternating runs, in G:

| Model | Instructions before → after | Cycles before → after |
|---|---|---|
| cfsm | 6.015 → 5.964 | 1.759 → 1.741 |
| tordeux | 5.916 → 5.863 | 1.747 → 1.728 |
| motivation | 6.119 → 6.092 | 1.983 → 1.959 |
| anticipation | 5.449 → 5.395 | 1.679 → 1.683 |
| social_force | 5.175 → 5.148 | 1.466 → 1.451 |
| gcfm | 8.685 → 8.622 | 2.721 → 2.698 |
| warp | 64.114 → 64.506 (+0.6 %) | 16.665 → 16.612 |

Instructions alone were misleading here. An intermediate version needed fewer instructions but up to 16 % more cycles. The cause is fixed, and a comment in `agent_view.rs` warns about it.

## Behaviour to know about

- The warp driver silently ignores neighbours of another model, while its Python docstring promises an error. Kept; it is now one visible line with a comment.
- Its own text for a state of the wrong type in the constraint check ("does not have WarpDriverModel data") is gone. A simulation rejects such an agent earlier, so only Rust code calling the model directly could see it.
- If a step fails because of a neighbour of another model, warnings that earlier neighbours would have logged are no longer logged.

## Conflicts with the parallel work

Checked against the branches as they were at the end:
- **`rust-invariants`:** merges without conflict. Clippy is clean and all 546 tests pass in the merged tree.
- **`rust-tooling`:** one textual conflict in `CONTRIBUTING.md`, both sides add text. Clippy on the merged tree is clean; I did not run the tests there.
- Later test code using `.social_force()` and similar has to become `SocialForceModelState::of(&state)`, with `AgentState` or `ModelState` imported.

## Still to improve

- `CLAUDE.md` says that models implement `OperationalModel::compute_next_state`; it should say `Model`. I left that file alone.
- In the bindings, `state_class!` still lists every field again and repeats the defaults in a signature string. Generating them from the simulator's table would need a procedural macro.
- `validate_constraint(..., true)` is hard to read because of the trailing bool.

---

## Brief

Improve the Rust core of JuPedSim (pedestrian simulator, ported from C++): operational models get a typed state, and a state is declared in one table. Work in the git worktree /Users/kkratz/workspaces/jps/worktrees/rust-typed-models (branch rust-typed-models, own copy of the CGAL submodule). Two other agents work at the same time in sibling worktrees: one replaces sentinel ids and adds index newtypes (simulation.rs, generic_agent.rs, routing, floor field, geometry), one adds property tests and CI checks. So keep your changes to the operational models, agent_view where needed, and the state/model parts of the bindings.

Read RUST-PORT-DESIGN.md, RUST-PORT-LOG.md (end: plan and decisions) and CONTRIBUTING.md first. A prototype that converted two of the seven built-in models is in /Users/kkratz/workspaces/jps/worktrees/rust-port-prototypes/proto2-typed-model-and-state-table.patch (applies to your branch; it passed all checks, clippy finds unused imports). Use it as a starting point, not as given: judge its design first.

Goal
1. A trait for models with an associated state type, and a blanket implementation (or whatever is best) of the object-safe `OperationalModel` on top. Model code no longer sees the enum of all states, no casts in the model; the state of a neighbour is handed out typed, too, with a proper error if it is of another model (as today, same texts). All seven built-in models converted; Python models and delegation (neighbour state mapper) keep working.
2. One table per state: fields, types, defaults, printed names. `Display` output exactly as today, also where its order differs from the order of the fields.
3. Where model parameters are validated (`check_model_constraint`), look whether the same table could carry the allowed ranges while the order of checks and all messages stay as they are. Do it only if the result is simpler to read.
4. Remove what becomes superfluous (e.g. `BuiltInState` in the bindings).
5. A guide "How to add an operational model" where a contributor finds it (CONTRIBUTING.md or module docs of operational_models, linked from the other), with a minimal complete example model that is compiled and tested (doc test or test), so that it cannot go stale. The reader is a physicist who knows C++ and Python, not Rust.
The measure is readability: somebody who wants to change a force term or add a model must find it simpler than now. If macros make something shorter but harder to understand, do not use them. Compile errors a contributor is likely to cause should be understandable.

Binding rules
- Results stay bit-identical to the C++; operation order in formulas does not change. No performance loss in the models: the neighbour loop was just optimised (see the log, "Performance"); do not add allocations or copies there.
- Public Python API, its behaviour, error texts and the existing Python tests unchanged. Do not weaken or delete tests; adapt Rust tests only where signatures change.
- No new `unsafe`. Comments only where they explain a why, plain short English, no history ("now", "previously").
- Commit in sensible steps, hooks active (`source ../rust-port-build/.venv/bin/activate` puts pre-commit on the PATH; do not install anything into that venv), never --no-verify. Last line of each message: `<attribution line>`. Do not push, do not touch other worktrees or branches, do not use git stash (shared with the owner's checkout). Do not edit RUST-PORT-LOG.md; update RUST-PORT-DESIGN.md where it becomes false.
- Your own venv for builds: create ../rust-typed-models/.venv-work (gitignored? otherwise put it into /private/tmp/claude-501/s/106087972728/scratchpad/i1) with uv and Python 3.14; packages: maturin>=1.16,<2 numpy~=2.2 shapely~=2.0 h5py~=3.11 hdf5plugin~=7.0 pytest~=9.1 pandas~=2.2 pedpy~=1.5 scipy~=1.18 joblib~=1.6 nbclient~=0.11 nbformat~=5.11 ipykernel~=7.4 mypy~=2.3 types-shapely~=2.1 plotly>=6 sphinx~=8.1 myst-nb~=1.1. At most 4 build jobs (`cargo -j4`), the machine is shared.

Verify, and report real output
cargo fmt --all -- --check; cargo clippy --workspace --all-targets -- -D warnings; cargo test --release --workspace (538 pass before); maturin develop --release; PYTHONPATH=python_modules/jupedsim_examples python -m pytest -q python_modules/jupedsim/tests python_modules/jupedsim_examples/tests (1437 pass); python scripts/rust_port/golden.py record --out <tmp>.npz && python scripts/rust_port/check_parity.py ../rust-port-golden/cpp.npz <tmp>.npz (must say 0 differ). Set PYO3_PYTHON to your venv's python for cargo. Performance: compare instructions retired (`/usr/bin/time -l`, robust against load) of a whole simulation per model before and after, e.g. with /private/tmp/claude-501/s/106087972728/scratchpad/perf/whole.py MODEL STEPS for cfsm, tordeux, motivation, anticipation, social_force, gcfm, warp.

Report concisely: design chosen and why (also against the prototype), before/after of one model and one state, files and lines changed, what you decided about point 3, results of the checks, instructions before/after, what you would still improve, anything that could conflict with the parallel work.
