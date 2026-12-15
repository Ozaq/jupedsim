# Invalid states unrepresentable

Final report of a subagent of the port, unedited. Its brief follows the report.

The work is done: 7 commits on `rust-invariants` (`fe0233ec4`..`f0d2981f9`), not pushed, worktree clean, hooks active. All checks you listed pass, and results are identical to the C++.

## Types introduced

```rust
// libsimulator/src/routing_target.rs
pub enum RoutingTarget {
    Stage { route_id: RouteId, stage_id: StageId, destination: DestinationId },
    Location(Location),            // steered, on no route
}
// libfloorfield/src/lib.rs; RegionId and RingEdge re-exported by simulator::geometry
pub struct RegionId(pub usize);
pub struct DestinationId(pub usize);
pub struct RingEdge { pub ring: usize, pub index: usize }   // also Region::rings()
```

- **`RoutingTarget`**
  - `GenericAgent` lost the fields `route_id` and `stage_id`. `agent.route_id()` and `agent.stage_id()` now return an `Option` read from `current_target`.
  - There are only these two states. Stages are never removed, and route, stage and destination now change in one place, `strategical_desicion_system::follow`, which `add_agent`, `reroute` and the per-step move all use.
  - The type does not enforce that `destination` belongs to `stage_id`. It is a copy that saves a lookup per agent and step, and only `follow` sets it.
- **No `INVALID` ids any more.**
- **`RegionId` / `DestinationId`**
  - They prevent swapping the two arguments that most floor field and routing functions take together.
  - `Destination` in the simulator (`destination.rs`, 95 lines) is gone. It wrapped the index and forwarded every call to the engine.
- **`RingEdge`** replaces a struct in the simulator, two fields in the floor field's `Seam`, and a `(u32, u32)` tuple.

`GenericAgent` shrinks from 304 to 288 bytes.

Most telling place, `record_reached`:
```rust
// before
let target = if agent.route_id == RouteId::INVALID {
    let RoutingTarget::Location(target) = agent.current_target else {
        return Err(Error::Internal(format!("Agent {} has neither a route nor a location to go to.", agent.id)));
    };
    ...
} else { let stage = stage_manager.stage(agent.stage_id)?; ... };
// after
let target = match agent.current_target {
    RoutingTarget::Location(target) => { ... }
    RoutingTarget::Stage { stage_id, .. } => { ... }
};
```

Smaller ones of the same kind:
- **Floor field solver:** takes `seeds: &[(u32, f32)]` instead of two slices where an empty second one meant "all 0".
- **Region graph:** `checked_seams` checks it and returns the seams, instead of looking them up again with an `expect`.
- **Region split:** `None` instead of `usize::MAX` for "no patch", and no `alive` flag, since the union-find already says it.
- **Tracing:** no `failed` flag, since the missing writer says it, and no "session 0".

## Removed checks and tests
- **Checks:**
  - "neither a route nor a location to go to"
  - two unreachable "unknown agent" errors in `reroute`
  - the assert on equally long seed slices
  - `expect("a validated seam")`
- **Tests:** one, `invalid_value_compares_to_itself`. `invalid_value_is_not_first_id` stays and uses `Id::from(0)`. That makes 537 Rust tests instead of 538. The other test changes are mechanical.

## Left as it is
- **Id 0 in a transition** still gives "... transition target id is invalid." I first removed the check, but the C++ recordings contain this error. `Display` of an agent still prints `route=0` when it has none, as the C++ does.
- **`closed` flag next to `Option<RoutingEngine>`:** reading the `Option` would borrow the engine, which could make a change on another thread fail.
- **`GeometryBuilder::built`:** Python can call `build()` twice and expects that error.
- **Empty name means no name:** Python sees it, and `Option<String>` would allow `Some("")`.
- **Leaving agents:** `agent.leaving` and the list `marked_for_removal` say the same thing twice.
- **`Callback.dt` is NaN** when a custom model is not called for a step. That is the same sentinel pattern and worth fixing, but in code the typed-model agent is rewriting.
- **Not worth a type or little gain:**
  - cells, agent indices and patch ids as plain integers
  - `PathPoint.t`, only valid on a halfedge (C++ bridge)
  - a route's "at least one target", checked twice
  - the solver's `width, height, cell_size`, which could be one `GridParams`
  - travel times and halo of a region as separate vectors

## Size
53 files, +1114/−1062. Code without tests went from 8,776 to 8,744 lines in the files touched, so this is clearer rather than shorter. Test code is 81 lines longer, mostly `RegionId(0)` and line breaks. `RUST-PORT-DESIGN.md` and `libfloorfield/DESIGN.md` are updated. No new `unsafe`.

## Checks
- **fmt, clippy:** clean.
- **`cargo test --release --workspace`:** 537 passed, 0 failed.
- **Python:** 1437 passed, 70 slow ones deselected by default and not run.
- **Golden:** "471 arrays and 53 logs compared, 0 differ".
- **1000 new random simulations (700000 to 700999):** 203,224 + 239,178 results compared, all identical. The C++ hung once, in scenario 700455 while adding a stage (looks like C13). The rest of that scenario is not compared.
- **Performance:** medians of three runs, cost per step from 1000 minus 200 steps. Setup time is unchanged (about 20.5 ms).

| | Instructions per step, before → after | Cycles, after/before |
|---|---|---|
| cfsm | 15.766 → 15.763 M | 0.998 |
| social_force | 12.727 → 12.673 M | 1.002 |

## Parallel work
- **`rust-typed-models`:** its tracked changes as of now, uncommitted ones included, apply to this branch without textual conflict. I did not build the combination.
- **`rust-tooling`:** its new property tests will not compile after the merge. `libsimulator/tests/properties/simulation.rs` needs `RegionId(0)` in lines 112 and 158, and `geometry_builder.rs` passes plain integers as region ids around lines 242 to 272. Its `#![forbid(unsafe_code)]` lines are fine with my changes.
- **Any new test** that uses `agent.route_id` / `agent.stage_id` as fields, `INVALID`, `Destination`, `SeamEdge` or `solve_into_seeded` needs the new names.

---

## Brief

Improve the Rust core of JuPedSim (pedestrian simulator, ported from C++): make invalid states unrepresentable where the port still uses sentinel values and bare integers. Work in the git worktree /Users/kkratz/workspaces/jps/worktrees/rust-invariants (branch rust-invariants, own copy of the CGAL submodule). Two other agents work at the same time in sibling worktrees: one gives the operational models a typed state (libsimulator/src/operational_models, the state parts of the bindings), one adds property tests and CI checks. Stay out of the operational models except for unavoidable mechanical changes.

Read RUST-PORT-DESIGN.md, RUST-PORT-LOG.md (end: plan and decisions) and CONTRIBUTING.md first.

Goal
1. `GenericAgent` keeps `route_id`, `stage_id` (both `INVALID = 0` when steered) and `current_target`, which have to agree; strategical_desicion_system.rs has a runtime error for the combination that must not occur. Replace them by a type that can only express what exists: steered to a location, or on a route with its route, stage and destination (check the code for the real set of states, e.g. after removal of a stage or between strategical and tactical step). Remove the `INVALID` ids altogether if nothing needs them, and use `Option` where something can be absent. Look for the same pattern elsewhere: flags that go together, magic indices, "empty means", pairs of values of which one tells whether the other is valid.
2. Newtypes for region and destination indices (and others you find worthwhile, e.g. faces, vertices, grid cells) where plain `usize` are passed around, also across libfloorfield and libsimulator. Judge case by case: a newtype must prevent a mix-up that could really happen; do not wrap everything, and keep indexing readable.
3. Errors and checks that become impossible are removed, together with tests that can no longer be written; say which ones.
Other places where the type system could carry an invariant that comments or runtime checks carry now: do those that make the code simpler, list the rest.

The measure is readability for people who know C++ and Python better than Rust. Less code and fewer checks are good signs; type gymnastics is a bad one.

Binding rules
- Results stay bit-identical to the C++, including the order in which things happen, ids and events. No performance loss: size of `GenericAgent` (304 bytes) should not grow; it is copied every step.
- Public Python API, its behaviour, error texts and the existing Python tests unchanged (Python sees None for absent route and target already). Do not weaken tests.
- Ids stay unique in the process (decision D8).
- No new `unsafe`. Comments only where they explain a why, plain short English, no history ("now", "previously").
- Commit in sensible steps, hooks active (`source ../rust-port-build/.venv/bin/activate` puts pre-commit on the PATH; do not install anything into that venv), never --no-verify. Last line of each message: `<attribution line>`. Do not push, do not touch other worktrees or branches, do not use git stash (shared with the owner's checkout). Do not edit RUST-PORT-LOG.md; update RUST-PORT-DESIGN.md where it becomes false.
- Your own venv for builds in /private/tmp/claude-501/s/106087972728/scratchpad/i2 (uv, Python 3.14; packages: maturin>=1.16,<2 numpy~=2.2 shapely~=2.0 h5py~=3.11 hdf5plugin~=7.0 pytest~=9.1 pandas~=2.2 pedpy~=1.5 scipy~=1.18 joblib~=1.6 nbclient~=0.11 nbformat~=5.11 ipykernel~=7.4 mypy~=2.3 types-shapely~=2.1 plotly>=6 sphinx~=8.1 myst-nb~=1.1). At most 4 build jobs (`cargo -j4`), the machine is shared.

Verify, and report real output
cargo fmt --all -- --check; cargo clippy --workspace --all-targets -- -D warnings; cargo test --release --workspace (538 pass before); maturin develop --release; PYTHONPATH=python_modules/jupedsim_examples python -m pytest -q python_modules/jupedsim/tests python_modules/jupedsim_examples/tests (1437 pass); python scripts/rust_port/golden.py record --out <tmp>.npz && python scripts/rust_port/check_parity.py ../rust-port-golden/cpp.npz <tmp>.npz (must say 0 differ). Set PYO3_PYTHON to your venv's python for cargo. Additionally new random simulations against the C++ build: scripts/rust_port/simulation_vectors.sh ../rust-port-cpp-ref-build <file> <first> <count> 30 80 40, then JPS_SIMULATION_VECTORS=<file> cargo test --release -p simulator --test simulation_vectors -- --nocapture; take first=700000 and 1000 scenarios (the C++ hangs in about one of 1000 because of a known bug, C13: then continue after that scenario; only kill processes you started). Performance: compare instructions retired (`/usr/bin/time -l`) before and after with /private/tmp/claude-501/s/106087972728/scratchpad/perf/whole.py MODEL STEPS for cfsm and social_force.

Report concisely: the types introduced with their definitions, what each prevents, before/after of the most telling place, what you left as it is and why, removed checks and tests, files and lines changed, results of the checks, anything that could conflict with the parallel work.
