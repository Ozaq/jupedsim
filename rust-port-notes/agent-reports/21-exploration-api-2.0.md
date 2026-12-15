# Exploration api 2.0

Final report of a subagent of the port, unedited. Its brief follows the report.

# JuPedSim 2.0 Python API: recommendations before the release

Basis: `rust-port` at 5b9baab60, copied to a scratch tree. I read the C++ reference (471f1ef12) and v1.4.3, and read GitHub with `gh`. Nothing was changed in the repository, its worktrees or on GitHub.

Marking used below: **(ran)** = executed on this Mac, release build, own venv, single runs; **(read)** = from code or docs; **(est.)** = my estimate.

## Summary

The concepts are sound: regions and locations, targets and routes, handles, per-agent states, `fork()`. What would be regretted is narrower:

- getting results out is the largest pain;
- the common case needs too much ceremony;
- ids and state values cannot be relied on;
- the surface is uneven in many small ways that freeze with 2.0.

I built four prototypes. With all four applied, the golden harness gives 50 of 53 scenarios identical bit for bit, including every trajectory **(ran)**. The other 3 are logs of error cases that the prototypes change on purpose.

## 1. Changes I would make before 2.0

### 1. Results as arrays, from file or memory, with the events of the whole run (prototype 1)

Today **(ran, `use/p7_analysis_before.py`)**:
```python
events = []
while sim.agent_count() > 0:
    sim.iterate()
    for r in sim.removed_agents():          # lost unless polled after every iterate()
        events.append((r.agent_id, r.time))
with Hdf5TrajectoryLoader(out) as loader:
    for rid in loader.load_region_ids():    # one call per region, each reads the whole dataset
        res = loader.load_region_trajectory(rid)
        df = pd.DataFrame(**res["frame"])   # id and frame are uint64, z is dropped, no time
```
- The only route to PedPy is `jupedsim.internal.notebook_utils.read_hdf5_file`, whose module says "Do not use the code here". It is used 64 times in the repository.
- PedPy 1.5.2 has no loader for the 2.0 file. [PedPy #603](https://github.com/PedestrianDynamics/PedPy/issues/603) is closed as completed, but I found no loader in the release or on main **(read)**.
- The team's own runner re-implements `trajectory_dataframe()` and `as_pedpy_trajectory()`, including a cast from uint64 to int64.

Proposal:
```python
run = jps.load_trajectory("run.h5")       # or jps.TrajectoryRecorder(), no file
run.to_dataframe()                        # id, frame, time, x, y, z, region_id (int64/float64)
run.removals; run.reached_targets         # structured arrays, whole run
traj, area = run.to_pedpy(region=upper)
```
- Who gains: everyone who measures; the V+V code.
- Breaks: nothing. It adds an optional `TrajectoryWriter.write_events` hook and an optional `/events` group in the file; the schema version stays.
- Effort: 3 to 5 days with docs **(est.)**.
- Rust: not needed.

### 2. Short forms for the common set-up, and `run()` (prototype 2)

Of 185 `add_route` calls in docs, notebooks, examples and tests, 147 are the single "walk to this target" route and 21 are plain chains. Of 262 literal `Exit`/`Waypoint` descriptions, 250 have one area. There are 48 hand-written `while … agent_count() > 0` loops **(ran, count over 469 files)**.

```python
# today
exit_ = sim.add_target(jps.Exit([(shapely.box(9, 4, 10, 6), room)]))
route = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, exit_)])
for p in positions:
    sim.add_agent(room.at(*p), route=route)
while sim.agent_count() > 0 and sim.iteration_count() < 5000:
    sim.iterate()
# proposed; the long forms stay
exit_ = sim.add_target(jps.Exit(shapely.box(9, 4, 10, 6), room))
route = sim.add_route(exit_)              # or [waypoint_a, waypoint_b, exit_]
sim.add_agents(positions, region=room, route=route, desired_speed=speeds)
result = sim.run(max_time=120)            # reason: "empty" | "max_time" | "until"
```
Also in the prototype: `elapsed_time()`, `iteration_count()`, `agent_count()` and `delta_time()` still answer after `close()`. I ran into "not allowed in state Closed" twice myself when printing after a `with` block.

- Who gains: beginners; every doc page; coding agents writing scripts.
- Breaks: one existing test, which pins the Closed error. Wrong `Exit` shapes now fail at construction with a `TypeError` that says what is expected.
- Effort: 2 to 3 days **(est.)**.
- Rust: not needed.

### 3. Ids that are reproducible (not prototyped)

```python
run()  # agent ids 1, 2, 3
run()  # agent ids 4, 5, 6: the same script, the same process (ran)
```
- Agent, target and route ids continue across simulations in a process. Re-running a notebook cell, or a sweep in a process pool, gives other ids in the output files.
- A refused `add_agent` uses up an id: after three refusals the next agent got id 5 **(ran)**. This is [discussion #1667](https://github.com/PedestrianDynamics/jupedsim/discussions/1667), reported for 1.4.2.
- Positions do not depend on ids: bit-identical for three models **(ran)**.

Proposal: count per simulation, and assign the id when the agent is accepted. D8 in the log decided against this because of `sim.agent(17)` with a foreign id. Handles already check their simulation; raw ints cannot be protected either way.

- Breaks: ids of the second and later simulation in a process, and ids after refused adds. Results do not change.
- Effort: 3 to 5 days per core plus new recordings **(est.)**.
- Rust: not needed; the golden harness docstring says both builds count per process.

### 4. Checked changes of a running agent; states as values; models not consumed (prototype 4)

```python
agent.state.desired_speed = -1   # accepted; add_agent rejects the same value
sim.iterate(100)                 # SimulationError: move_on_surface(): path hit a wall (ran)
agent.state.radius = float("nan")                  # accepted (ran)
jps.SocialForceModelState() == jps.SocialForceModelState()   # False; no repr; not picklable
jps.SocialForceModel(body_force=1).body_force      # AttributeError: parameters are write-only
jps.Simulation(model=m, ...)     # second use of m: ValueError "consumed"
```
- An existing test sets `agent.state.radius = 4.0`; the allowed range ends at 2 m.
- The internal scenario code keeps its own table of bounds, `FIELD_BOUNDS`, because the API cannot be asked.
- Messages name parameters that do not exist in Python: `v0`, `timeGap`, `strengthNeighborRepulsion`.

Proposal:
- The setter of a walking agent asks the model before it changes anything.
- States get `repr`, `==` and pickling.
- A model object describes a model and can be reused.
- Messages use the Python names.
- Later: parameter metadata (unit, range, default) from the state table.

- Who gains: sweeps (config goes to worker processes); everyone who changes agents during a run.
- Breaks: invalid values raise where they were silent; states become unhashable.
- Effort: the range check has to be split from the contact check in every model. I did 1 of 7. About 3 to 5 days per core **(est.)**.
- Rust: reuse is free, since models are already `Clone` for `fork()`. C++ needs a `clone()` per model **(read)**.

### 5. All agents as arrays, in and out (prototype 3)

Only positions come in bulk today. `agent_locations()` returns a 3-tuple that cannot grow. Its own ids are refused by the lookups:
```python
ids, xyz, region_ids = sim.agent_locations()
sim.agent(ids[0])         # InvalidTypeError: key must be an agent id or name, got uint64 (ran)
ids - 5                   # wraps around: uint64
```
With 5,000 agents **(ran)**:

| Operation | Time |
|---|---|
| One iteration | 5.5 ms |
| Read one state field in a loop | 4.0 ms |
| Set one state field in a loop | 4.4 ms |
| `agent_arrays()`, 20 columns | 0.21 ms |
| `set_agent_states(ids, desired_speed=v)` | 0.38 ms |

Proposal:
```python
data = sim.agent_arrays()   # dict of arrays by ascending id: id, x, y, z, region_id,
                            # target_id, route_id, leaving, route_orientation_*, every state field
sim.set_agent_states(data["id"][on_stairs], desired_speed=0.7)
```
Decide now: the return type (a dict can grow), the order (the core already sorts by id; the docstring says "unspecified"), and signed 64-bit ids.

- Breaks: nothing.
- Effort: 2 to 3 days **(est.)**.
- Rust: not required, but the state table gave all 7 models for 117 lines. C++ needs per-model code.

### 6. One convention for the surface before it freezes

Each of these is cheap now and a break later. No Rust needed. About 3 days plus docs **(est.)**. Details are in the table in section 3.

- Exceptions: the cookbook says "catch `SimulationError`", but several errors are outside it.
- `current_target` returns `RouteTarget | Location`.
- The shortest-path engine has an implementation name and mixed argument types.
- `Region.polygon()` returns an opaque object.
- Seeds: `rng_seed=42` on models, `seed=None` on `distribute_*`.
- 72 top-level names include 8 tracing functions.
- `jupedsim.models` meant the built-in models in 1.x and means community models now.

### 7. Decide that built-in models and states are final

Nothing in the repository subclasses them except one test **(ran, grep)**. If 2.0 allows subclassing, the bindings must keep their pybind11-style machinery for years; see section 2. Decision only.

### 8. Record what a run was

The HDF5 file holds `dt`, `every_nth_frame` and the version. It holds no model, no parameters, no seed, no commit, no region or target names **(ran, file attributes)**. Write them as attributes. This is additive; item 4 makes the values readable. 1 to 2 days **(est.)**.

## 2. What to decide before 2.0, and what can wait

**Cannot be changed later:**
- id semantics (item 3);
- strictness of validation (item 4; `dt` in #1802);
- return shapes (`agent_locations` tuple, `load_region_trajectory` dict, the `current_target` union);
- the exception hierarchy;
- what is public: tracing, `Timer`, `jupedsim.internal`, the meaning of `jupedsim.models`, the visible module name `jupedsim.pyjupedsim`;
- names and defaults of seeds;
- whether built-ins can be subclassed;
- the `TrajectoryWriter` interface (abstract `every_nth_frame()`, the events hook).

**Additive, can come any time:**
- `run()`, `add_agents()`, arrays, recorder, `geometry.locate()`, `height=0.0` default, parameter metadata, generic typing of states;
- `fork(trajectory_writer=…)`;
- velocity per agent in the core and in files;
- speed factors per region (stairs), premovement, sources;
- the default of `worker_count`.

I would still ship items 1 and 2 with 2.0. They shape every page of the user guide (#1792), and 2.0 otherwise has no supported path to PedPy.

**What the Rust core makes cheap:**
- **Bulk get and set:** see item 5.
- **`fork()`:** an RL reset by fork took 0.022 ms against 1.3 ms for a rebuild, same episode **(ran)**. A fork cannot record, though: it has no writer.
- **Zero-copy views:** not worth it. Agents are an array of structs, and a copy of everything costs 4 % of an iteration.
- **Bindings:** 5,669 lines of Rust plus a hand-written 2,180-line `.pyi` **(ran, counts)**.
  - 1,014 of the stub lines are docstrings repeated from Rust.
  - About 280 lines exist only to behave like pybind11 classes: 11 two-phase constructors (92 lines), `late.rs` (71), `class.rs` (60), 5 `__deepcopy__`.
  - 30 classes are flagged `subclass` and `weakref`.
  - Handles exist twice: Python `Agent`, `_ModelStateHandle` and transitions over native `_Agent`, live states and `_*TransitionDescription`. Removing one layer would save roughly 250 to 400 further lines **(est., not built)**.
  - Generated stubs would remove the 2,180 lines. PyO3 could not do that well enough per the log; I did not retry.

## 3. Other findings

| # | Where | Problem | Proposal | Breaking | Effort | Priority |
|---|---|---|---|---|---|---|
| 1 | `Simulation(dt=)`, `iterate` | 0, negative, NaN accepted; `iterate(-1)` is a silent no-op (ran) | port #1802 to the Rust core | yes | S | high |
| 2 | Model constructors, `FloorfieldOptions` | `body_force=nan`, `num_samples=-1`, `cell_size=0` accepted at construction (ran) | check in the constructor | yes | S | medium |
| 3 | Step errors | `move_on_surface(): path hit a wall` names no agent, position or movement (ran) | add them | no | S | high |
| 4 | Exceptions | model reuse gives `ValueError`, `worker_count=-1` gives `TypeError`; `TrajectoryWriter.Error`, `Hdf5TrajectoryLoader.Error` and `JupedsimInternalError` are outside `SimulationError` (ran) | one base class, or correct the cookbook | yes | S | high |
| 5 | `Simulation(trajectory_writer=42)` | accepted; `AttributeError` at the first iterate (ran) | type check | no | XS | low |
| 6 | `agents()` | one-shot generator, while `targets()` and `routes()` are lists (ran) | list | minor | XS | medium |
| 7 | `current_target`, record `.target` | `RouteTarget \| Location`; `.name` fails for steered agents (ran, mypy) | `target` (or None) plus `steering_to` | yes | S | medium |
| 8 | `mark_agent_for_removal` | takes a handle only; records give ids; "must be a Agent" (ran) | accept an id; `agent.remove()` | no | XS | low |
| 9 | `SurfaceMeshShortestPathRoutingEngine` | `get_shortest_path` refuses Locations, `get_orientation` refuses tuples (ran) | Locations everywhere; shorter name | yes | S | medium |
| 10 | `Geometry` | no repr; lists instead of arrays; no way from (x, y, z) to a Location, though both cores have `get_location_near_z` (ran, read) | `geometry.locate(x, y, z=None)`, arrays | no | S | high |
| 11 | `Region` | `polygon()` returns `Polygon2D` with only `as_wkt()`; no `height` (ran) | return a shapely polygon; add `height` | yes | S | medium |
| 12 | `add_region` | `height` is required; 163 of 269 calls pass 0 (ran) | default 0.0 | no | XS | medium |
| 13 | Geometry input | `GeometryCollection` (what `dxf2wkt` writes), `MultiPolygon`, WKT text refused; a 3D polygon gives "expected a shapely.Polygon, got <POLYGON Z …> (of type Polygon)" (ran) | accept what unions to one polygon; say "has z" | no | S | medium |
| 14 | `distribute_*` | no `Region` accepted; `seed=None` is random, while models have `rng_seed=42` (ran) | accept a Region; one name; decide the default | yes | S | medium |
| 15 | Namespace | 72 names; 8 tracing functions and `Timer` at top level; `make_portal_boundary_index` already removed upstream (#1800) (ran) | `jupedsim.profiling`; follow #1800 | yes | S | medium |
| 16 | Native module | reprs like `<jupedsim.pyjupedsim.Geometry object at …>`; none for models or `Simulation` (ran) | `module = "jupedsim"`; reprs | no | S | medium |
| 17 | `timer_log_level`, `set_tracing` | magic ints 1 to 3, missing from the docstring; `set_tracing` has no docstring (read) | move to profiling | minor | XS | low |
| 18 | Writer and loader | `output_file=` against a positional `path`; a `str` path works in one only by accident; `every_nth_frame=4` is 25 fps only for dt 0.01 (ran, read) | same name; accept `str` | yes | XS | low |
| 19 | Custom models | `AgentStep` has no time and no agent id; a Python model instance can serve two simulations and is then shared silently (ran) | `step.time`, `step.agent_id`; document or copy | no | S | medium |
| 20 | Typing | `agent.state` is `Any`: a wrong state type or a typo passes mypy; the rest of the stubs caught my 6 planted errors (ran) | generic `Simulation[S]` | no | M | later |
| 21 | Logging | four global setters; the core logs in 5 places; nothing reaches `logging` by default (ran, read) | default to `logging.getLogger("jupedsim")` | no | S | low |
| 22 | Speed fields | 8 methods on `Simulation` taking (target, region) (read) | leave as is | no | none | none |
| 23 | Migration | no migration guide in the tree; queues and waiting sets are gone without a recipe. A waypoint plus my own FIFO took about 8 lines (ran, `use/p8_migrated_example4.py`) | guide and recipe | no | S | high |
| 24 | Stairs | slower walking on stairs is a per-step user loop; the V+V code has its own "zones" (ran, read) | region speed factor, after 2.0; it changes results when used | no | M | later |

## 4. Prototypes

All paths are under `/private/tmp/claude-501/s/106087972728/scratchpad/api/`. Each patch applies to 5b9baab60: I checked with `git apply --check` on a tree whose hashes for the touched directories equal those of the commit. The scratchpad does not survive a reboot, so copy `patches/` and `use/` if you want to keep them.

Baseline in my venv: 1436 tests pass. All four prototypes together: 1493.

| | Patch | What works | New tests | Before / after | What I learned |
|---|---|---|---|---|---|
| 1 Results | `patches/proto1-results.patch` (+541, Python only) | `Trajectory`, `TrajectoryRecorder`, `load_trajectory`, events to writers and into the file, `to_dataframe`, `to_pedpy` | 10 | `use/p7_analysis_before.py` (57 lines) to `use/p7_analysis_after.py` (35); same numbers | Events must be pushed by the simulation: a writer cannot poll them safely. My hook converts all records of an `iterate(count)` call each time; the binding should take an offset. Region and target names are not in the file. |
| 2 Set-up | `patches/proto2-setup.patch` (+480, Python only) | `Exit(area, region)`, `add_route(target or list)`, `add_agents`, `run`, values after close | 12, one of them bit-identical against the long form | `use/p1_student_before.py` to `use/p1_student_after.py`; with prototype 1: `use/p2_bottleneck_before.py` to `use/p2_bottleneck_after.py` (run function 57 to 32 lines, same results) | `add_agents` is not atomic: agents before a failure stay. That needs the core. Adding 5,000 agents one by one takes 14 ms, so this is convenience, not speed. |
| 3 Arrays | `patches/proto3-arrays.patch` (+423, bindings) | `agent_arrays`, `set_agent_states`, numpy integers as ids | 12, one bit-identical against the loop | `use/p5_rl_before.py` to `use/p5_rl_after.py`; same episode | Velocity is still missing: only two states have one. The core should keep the last movement. |
| 4 Values | `patches/proto4-values.patch` (+265, core and bindings) | checked setter (default model only), `repr`/`==`/pickle of all 7 states, reusable models | 22 | `use/p4_values_demo.py`, run on both builds | The core's `check_model_constraint` mixes range checks and contact checks. Only the first holds for a walking agent. |

- A combined patch is in `patches/all-prototypes-combined.patch`.
- Clippy and rustfmt are clean for 3, 4 and the combination.
- The `simulator` crate's tests pass with prototype 4, after I listed the new method in the reentrancy test.
- Not done in prototype 4: readable model parameters and a model `repr`; what `check_parameters` does during seeding.
- Ruff, pre-commit and docs were not run or written.

## 5. Odd, but should stay; ideas I rejected

**Should stay:**
- `region.at(x, y)` and `Location` instead of tuples: needed for floors above each other.
- Handles that resolve on every access: stale handles fail clearly.
- `agent.state.x = v`.
- "Return a new state" in custom models.
- A builder that is used up by `build()`.
- `add_target(Exit(...))` with description objects: `target.description` gives the input back.
- Records that cover the last `iterate()` call only: the recorder covers the run.
- `worker_count=0` as default: right for sweeps.
- `agent_count()`, `elapsed_time()` and `iteration_count()` as methods: about 300 call sites, and the one line of a 1.x script that still works.
- No observer system: declined in [#1448](https://github.com/PedestrianDynamics/jupedsim/issues/1448); `run(until=)` and the recorder cover the need.

**Rejected:**
- Zero-copy views into agent storage.
- `add_agent(route=exit_)`: hidden route objects; `add_route(exit_)` is enough.
- A gymnasium wrapper inside the package: `fork()` and arrays are the pieces it needs.
- A global seed function as in PyTorch: hidden state.
- xarray output: agents come and go, so the data is ragged.
- Bringing queues back into the core.
- Unit types.

**Taken from other libraries:**
- Mesa: `create_agents` with per-agent keyword arrays; `run_for` / `run_until`.
- TraCI: batch retrieval; `simulationStep(time)`.
- Vadere: the run's configuration stored with the output.
- PyTorch: `repr` and state as plain values.
- Scientific Python: the `seed`/`rng` convention; signed ids.
- PedPy: the column names.

## 6. Fit with open pull requests and issues

- [#1802](https://github.com/PedestrianDynamics/jupedsim/pull/1802) (time step validation): confirmed at 5b9baab60. It changes the C++ clock, so the Rust core needs the same. Same direction as item 4.
- [#1803](https://github.com/PedestrianDynamics/jupedsim/pull/1803) (exit areas): docstring only; a trivial text conflict with prototype 2 in `target.py`.
- [#1792](https://github.com/PedestrianDynamics/jupedsim/pull/1792) (2.0 user guide, +3,198 lines): every rename costs there, so decide items 2 and 6 before it lands. It also edits `notebook_utils`, which item 1 would replace.
- [#1734](https://github.com/PedestrianDynamics/jupedsim/pull/1734) (`worker_count` in C++): same name and meaning; default 4 against 0 here. The default can change later without breaking results.
- [#1752](https://github.com/PedestrianDynamics/jupedsim/pull/1752) (influence ranges): internal. If the ranges become parameters, they belong in the parameter metadata of item 4.
- [#1796](https://github.com/PedestrianDynamics/jupedsim/pull/1796) (NOMAD): untouched by items 1 to 5; touched only if `jupedsim.models` is renamed.
- [#1800](https://github.com/PedestrianDynamics/jupedsim/pull/1800) (merged 2026-12-14): removes the boundary index API upstream; the Rust port still exports it.
- [#1787](https://github.com/PedestrianDynamics/jupedsim/pull/1787) (stuck agents): adds a read-only `yield_time`. With prototype 3 it becomes a column, and `set_agent_states` must refuse it.
- [#1544](https://github.com/PedestrianDynamics/jupedsim/issues/1544), [#1571](https://github.com/PedestrianDynamics/jupedsim/issues/1571), [#1406](https://github.com/PedestrianDynamics/jupedsim/issues/1406) (examples, shared scenario layer, PedPy confusion in notebooks): items 1 and 2 remove much of what that layer does.
- [Discussion #1667](https://github.com/PedestrianDynamics/jupedsim/discussions/1667): item 3.

## 7. What I did not look at

- Linux, Windows, Python 3.12 and 3.13, free-threaded Python.
- The C++ build: read only, not run.
- The viewers, the V+V notebooks, the website build, `dxf2wkt`.
- The prototypes with `worker_count > 0` or several threads.
- Travel-time snapshots in the HDF5 loader, and the speed-field API beyond reading it.
- Generated stubs.
- Timings are single runs on one Mac. Effort figures and the binding savings beyond the counted lines are estimates.
- The slow tests (70 deselected) were not run; 5 tests are skipped in my venv for missing packages.

Scratch tree: `/private/tmp/claude-501/s/106087972728/scratchpad/api/tree`, its own git repository with branches `base`, `proto1-results`, `proto2-setup`, `proto3-arrays`, `proto4-values`, `combined`. Environment: `/private/tmp/claude-501/s/106087972728/scratchpad/api/env.sh`.

---

## Brief

Explore how the public Python API of JuPedSim, a pedestrian dynamics simulator, should be improved before its 2.0 release. The project owner asked for this and said: we are before a 2.0 release, so we are not bound to any backwards compatibility. The result is a set of recommendations with evidence and prototypes. They decide what is done, so nothing is merged.

"Not bound" refers to the API as it is in the repository today, which already differs a lot from the released 1.4.x. Breaking changes are welcome where they make the API clearly better; they still cost users who come from 1.x and the team's own docs, notebooks and V+V cases, so each one has to earn its place. Look for what will be regretted if 2.0 ships with it, because after 2.0 it is fixed for years.

Where
- Git worktree /Users/kkratz/workspaces/jps/worktrees/rust-port, commit 5b9baab60: the version with the Rust core (ported from C++, bit-identical results). Python package python_modules/jupedsim/jupedsim (public API; `pyjupedsim.pyi` is the native module), bindings python_bindings_jupedsim, core libsimulator. Users of the API: jupedsim.org/docs (user guide, cookbook, migration guide if there is one), notebooks, examples, python_modules/jupedsim_examples, jupedsim/internal (scenarios, validation and verification), jupedsim_vis, community models in jupedsim/models, the tests.
- RUST-PORT-DESIGN.md, RUST-PORT-LOG.md: background, decisions, what the bindings do only to imitate pybind11, oddities of behaviour that were kept on purpose (C*, above all C4, C8, C11, C14, C15) and may now be changed.
- The C++ version of the same API: /Users/kkratz/workspaces/jps/worktrees/rust-port-cpp-ref (commit 471f1ef12 of upstream master). It is open whether 2.0 ships with the C++ or the Rust core, so say for each proposal whether it depends on Rust.
- The released API: tag v1.4.3 (`git show v1.4.3:python_modules/jupedsim/jupedsim/...`).
- Open pull requests and issues of PedestrianDynamics/jupedsim, readable with `gh` (read only): users' complaints and wishes, and work under way, e.g. #1752 (influence ranges of models), #1792 (2.0 user guide), #1796, #1800, #1802 (time step validation), #1803 (exit areas), #1734 (worker_count), and discussions about the 2.0 API.

How to go about it
1. Use the API as different people do, and write the code down: a student's first simulation; a bottleneck study with a parameter sweep and measurements (density, flow, travel times); an evacuation of several floors with stairs and changing routes; a custom model in Python; somebody who steers agents step by step (games, reinforcement learning); somebody who builds geometry from CAD, WKT or shapely; somebody who analyses results with numpy, pandas, PedPy; migration of a 1.x script. Note every place where you had to look something up, repeat yourself, convert by hand, or where a mistake went unnoticed or gave an unhelpful message.
2. Compare with APIs people know and like in neighbouring fields (e.g. Mesa, SUMO/TraCI, Vadere, gymnasium, PyTorch-style parameter access, numpy/pandas/xarray conventions, shapely, PedPy): what could be taken over, what not.
3. Look at least at: names and concepts (Simulation, Region, Target, Exit, Waypoint, Route, transitions, AGENT_LOCATION, steering, floor field options, speed fields); construction of geometry and routes; adding many agents at once and reading or setting the states of all agents as arrays; units, ranges, defaults and validation of parameters; the split between model and agent state, and discoverability of parameters; results: trajectories, events (targets reached, removals), writers, in-memory recording, direct use in pandas and PedPy; time: dt, iterate(n), run until a condition, progress, callbacks and observers, stop conditions; randomness and seeds; errors and messages; handles and ids; context manager and close(); typing and stubs; reproducibility (saving a configuration, fork()); threads, worker_count and its default; logging and tracing; what is public that should not be; what is missing for common tasks and done by every user again; consistency of argument order, keyword-only arguments, properties versus methods, singular and plural; whether the native module should show through.
4. What the Rust core makes cheap: array access without copies where it is safe, bulk operations, fork-based features, enums with data, generated or simpler bindings once pybind11 no longer has to be imitated (how much code of the bindings would go, with numbers).
5. Make prototypes of the three to five strongest proposals in your own copy: working code with a few tests and the before/after of a realistic user script. Short and honest is better than complete. One of them should be about the largest pain you found in step 1.

Rules
- Read-only towards the repository, all its worktrees, the reference and its build: no edits, builds, commits, stashes or branch operations there. The git directory is shared with the owner's checkout. Nothing is pushed, posted or commented on GitHub or anywhere else, no further agents, no system-wide installs. Reading public documentation and packages on the web is fine; nothing about the owner goes out.
- Work in /private/tmp/claude-501/s/106087972728/scratchpad/api (copy of the tree with `cp -Rc`, without `target`), with its own CARGO_TARGET_DIR and Python venv (uv; packages as in /Users/kkratz/workspaces/jps/worktrees/rust-port-build/.venv, which must not be changed). Save each prototype as a patch file that applies to 5b9baab60.
- Simulation results must not change through an API proposal unless you say so explicitly and justify it.

Report in concise, plain English, for a small team of physicists and engineers:
- The five to eight changes you would make before 2.0, most important first: what is wrong today (with the user code that shows it), the proposal as code, who gains, what breaks, effort, depends on Rust or not.
- What has to be decided before 2.0 because it cannot be changed later, and what can be added any time after and should wait.
- A table of all other findings: where, problem, proposal, breaking yes/no, effort, priority.
- Prototypes: what works, before/after script, tests, patch path, what you learned.
- What looks odd but should stay, with the reason. Ideas you rejected.
- How proposals fit to the open pull requests and issues, with links.
- What you did not look at. Distinguish what you ran from what you read or assume.
