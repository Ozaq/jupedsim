# Fork

Final report of a subagent of the port, unedited. Its brief follows the report.

`Simulation.fork()` is done on branch `rust-fork`: 5 commits on top of 2246b9693, hooks active, not pushed, worktree clean. Every check you asked for passes at the last commit, 393f0f744.

## Design
- **Core API:** `Simulation::fork(&self) -> Result<Simulation>`. There is also `fork_with(copy_model)`, which the bindings need because a Python model has to learn which simulation its copy runs in.
- **Copied:**
  - agents with their random streams, and the model with its seeder
  - routes with their round-robin state, stages with their counts
  - clock, records, pending removals, name table, neighbor grid
- **Not copied:**
  - The previous generation of agents. Nothing needs it before the next step replaces it.
  - The shortest-path tree. CGAL's tree cannot be copied, so it is rebuilt on demand; steered agents still match bit for bit.
- **Shared:** the geometry, and per region or target the grids, speed fields and solved floor fields. These sit behind `Arc`s and are replaced, not changed in place, while the other simulation still uses them.
- **Models:** `Model` now requires `Clone`; all built-in models already had it. A Rust model that implements `OperationalModel` directly and has no `fork` fails with a clear error.
- **Forgotten fields:** the structs are copied field by field, so a field added later without being copied does not compile.
- **While something runs:** same rule and text as elsewhere: `fork is not allowed while iterate is running`, `fork is not allowed in state Closed`. While the model is being copied, changing calls are rejected with `... while fork is running`; reading works.
- **Timers and trace:** the fork's timers start at zero with the same log level. The trace belongs to the process, as before.

## Python models
The model and the states of all agents are copied with `copy.deepcopy`, in one call, so references between them survive.
- **Why not share the model or use `copy.copy`:** it goes wrong silently. ORCA, PLEdestrians and SPH crowds hold a `np.random.Generator`, and delegating models hold a built-in model with its seeder. I tried it: the ORCA and delegating-model tests then diverge.
- **Why not share the states:** the framework only checks that a step returns a different object, not that states are immutable.
- **References to the simulation:** a model or state that holds the simulation, or an agent, route or target of it, refers to the fork in its copy.
- **What cannot be copied** (e.g. a lock) raises a `SimulationError` that names the cause and suggests `__deepcopy__`. A class can use that to share large constant data.
- **Still shared:** globals and class attributes (documented).
- **Additions this needed:** `__deepcopy__` on built-in models and states, `Geometry`, `Region` and `Location`.

## Python API
From the new cookbook recipe (`jupedsim.org/docs/cookbook/basics/fork.py`, shown in `basics.rst`):
```python
as_planned = simulation.fork()
blocked = simulation.fork()
for agent in blocked.agents():
    if agent.current_target == blocked.target("west"):
        agent.reroute(route=blocked.route("east only"))
```
- **Handles** belong to one simulation. The existing lookups give the counterpart, by id or name: `fork.agent(agent.id)`, `fork.target(...)`, `fork.route(...)`. Regions and locations work in both.
- **New ids** differ between the copies (documented). Names may be the same in both.
- **The trajectory writer** stays with the original. You can write a fork by calling a new writer's methods yourself; this is documented and tested with HDF5.
- **`deepcopy` and `pickle`** of a simulation still raise `TypeError`, now pointing to `fork()`. `copy.copy` is unchanged.

## Checks

| Check | Result |
|---|---|
| `cargo fmt --check`, clippy `-D warnings` | clean |
| Rust tests, release and checked | 576 passed, 2 ignored (565 before) |
| Python tests | 1470 passed (1437 before) |
| Golden scenarios | 471 arrays and 53 logs, 0 differ |
| Sphinx docs with `-W`, notebooks not run | succeeded (run before the last, Rust-only commit) |

- **Main Rust test:** all 7 built-in models on two floors, with every kind of transition, steering, speed fields, pending exits and removals, and agents added later. Forks and forks of forks are compared with a simulation that was never forked, after every iteration.
- **Other Rust tests:** independence in both directions, forks running in threads, and random operation sequences where a fork replaces the simulation after each step (also run with 2000 cases).
- **Do the tests notice mistakes?** I left out or altered six copied parts one at a time. Five were caught; the sixth, the reached-target records, was not, so I added an assertion for it but did not repeat that trial.
- **Existing tests touched:** additions only, in `test_examples.py`, `test_reentrancy.rs`, `hooked_model.rs`, `test_custom_model.rs` and `properties/simulation.rs`.

## Cost
Measured with 1000 agents, 4 million cells and 10 targets, where setup takes about 2.2 s and 240 MB:

| Model | Time per fork (median) | Memory per fork |
|---|---|---|
| Collision-free speed | 0.04 ms (one iteration: 1.3 ms) | 0.35 MB |
| Warp driver | 0.06 ms | 0.1 MB |
| Python model | 2.8 ms | 0.2 MB |

- Changing the default speed field in a fork and solving again took 1.7 s and 175 MB.
- The time per iteration for routing is unchanged within noise compared with the base commit.

## Open
- The fork's copy of a custom model cannot be reached from outside, so counters kept in the model cannot be read for a fork.
- `fork()` takes no `trajectory_writer=`.
- Attributes added by a subclass of `Simulation` are not copied; reading one raises `AttributeError`.
- A target not yet solved when forking is solved once in each copy.

## Merging with `rust-parallel`
I only read that worktree. Expect conflicts in `python_model.rs`, `operational_model.rs`, `operational_decision_system.rs`, the `simulation.rs` of core and bindings, `simulation.py` and the stubs.
1. **`supports_parallel_step`:** `PythonModel` now implements `OperationalModel` directly, not `Model`. The override returning `false` must end up in that impl; the default is `true`, so losing it would go unnoticed.
2. **`worker_count`:** `OperationalDecisionSystem::fork_with` will not compile until the workers are passed on.
3. **`PySimulation::fork`** has to go through their `SharedSimulation` and turns. Another thread will then probably wait instead of getting the error, which changes `test_fork_is_rejected_while_iterating[True]`.

`RUST-PORT-DESIGN.md` has a new "Forks" section.

---

## Brief

Add `fork()` to JuPedSim (pedestrian simulator, core ported from C++ to Rust): an independent copy of a running simulation that goes on exactly as the original would. Uses: "what if" branches from a common state, checkpoints in memory, reproducing a problem. Work in the git worktree /Users/kkratz/workspaces/jps/worktrees/rust-fork (branch rust-fork, own copy of the CGAL submodule). At the same time another agent adds parallel stepping (`worker_count`) and releases the GIL in a sibling worktree (operational_decision_system.rs, agent_generations.rs, locking in simulation.rs, bindings of the simulation), and the main session optimises `Geometry::clearance`. Keep changes outside of your topic small.

Read RUST-PORT-DESIGN.md, RUST-PORT-LOG.md (from "After the port: improvements" on; decision D8: ids are unique in the process) and CONTRIBUTING.md.

Wanted
- Core: `Simulation::fork(&self) -> Result<Simulation>`. Everything that influences the future is copied: agents with their random streams, routes with their round-robin state, stages, records, clock, speed fields, name table, pending removals. Agents, stages and routes keep their ids in the copy, so that ids noted before the fork work in both. New ones get new ids from the process-wide counters (they then differ between the copies; say so in the docs). The geometry is shared, it is immutable. Solved floor fields: share or copy so that forking a simulation with large floor fields is cheap, without making a later change in one visible in the other; measure time and memory.
- The continuation is bit-identical: forked after n steps and iterated m steps, both give the same as a simulation without fork. Test that for all built-in models, with routes of all kinds of transitions, several floors, steering, speed fields, pending exits, agents added and removed after the fork. Also: changes in one never show in the other.
- Models: built-in models are cloned. For a Python model, decide: share the same Python object (documented: a model with mutable attributes of its own is then shared) or fail with a clear error, or let the user decide. States of agents of a Python model are Python objects: sharing is right only if they are immutable; the framework requires `compute_next_state` to return a new state object, look at what is guaranteed and documented, and choose what cannot go wrong silently (e.g. copy.copy, or sharing if frozen).
- fork() while the simulation is iterating, from a callback or another thread: same rule and error text style as for other operations that need a consistent state. Closed simulations: error like the other methods. Timers and trace: sensible, documented.
- Python: `Simulation.fork() -> Simulation`, documented (docstring, stub, one short section with an example where it fits in jupedsim.org/docs). How do handles behave (Agent, Route, RouteTarget, Location belong to one simulation; give an easy way to get the counterpart in the copy, e.g. `fork.agent(agent.id)`; look at what exists)? A trajectory writer attached to the original does not follow into the copy; say so. `copy.copy`/`copy.deepcopy`/pickle of a simulation: today's behaviour stays, unless an obvious hint towards fork() is possible.
- Look whether what `fork()` needs makes the design better elsewhere (e.g. types that should be Clone), and keep it small: no serialisation to disk, no new dependencies.

Binding rules
- Results of everything else bit-identical, existing Python API and tests unchanged.
- No `unsafe`. Clippy lints of the workspace apply (no unwrap/expect/panic in the core). Comments only where they explain a why, plain short English, no history.
- Commit in sensible steps, hooks active (`source ../rust-port-build/.venv/bin/activate` puts pre-commit on the PATH; do not install anything into that venv), never --no-verify. Last line of each message: `<attribution line>`. Do not push, do not touch other worktrees or branches, do not use git stash. Do not edit RUST-PORT-LOG.md or CLAUDE.md; update RUST-PORT-DESIGN.md where it becomes false.
- Your own venv and builds in /private/tmp/claude-501/s/106087972728/scratchpad/i5 (uv, Python 3.14; packages: maturin>=1.16,<2 numpy~=2.2 shapely~=2.0 h5py~=3.11 hdf5plugin~=7.0 pytest~=9.1 pandas~=2.2 pedpy~=1.5 scipy~=1.18 joblib~=1.6 nbclient~=0.11 nbformat~=5.11 ipykernel~=7.4 mypy~=2.3 types-shapely~=2.1 plotly>=6 sphinx~=8.1 myst-nb~=1.1). At most 4 build jobs.

Verify, and report real output: cargo fmt --check; clippy -D warnings; cargo test --release --workspace and with --profile checked (565 pass before, 2 ignored); Python tests (1437 pass) as `PYTHONPATH=python_modules/jupedsim_examples python -m pytest -q python_modules/jupedsim/tests python_modules/jupedsim_examples/tests`; golden scenarios (`python scripts/rust_port/golden.py record --out X.npz`, `python scripts/rust_port/check_parity.py ../rust-port-golden/cpp.npz X.npz`: 0 differ); time and memory of a fork with 1000 agents and a large floor field.

Report concisely: design and decisions with reasons, what is shared and what copied, behaviour for Python models, API with the example from the docs, tests, checks, cost of a fork, what remains open, possible conflicts with the parallel work.
