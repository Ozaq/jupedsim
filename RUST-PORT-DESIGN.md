# Rust port: design

Binding for everyone working on the port. Decisions made along the way and their evidence are in
`RUST-PORT-LOG.md`.

## Intent

An experiment answering two questions: could Rust replace the C++ core, and can an agent do such a
port on its own? So: completeness, traceable evidence, and an honest list of gaps.

Goals
- `libsimulator` and the bindings in Rust (PyO3); the Python package `jupedsim` and its tests stay
  as they are.
- Trajectories **bit-identical** to the C++ build of the same commit on the same machine.
- End state: no C++ core, no pybind11, no CMake core build. Only the CGAL glue stays C++,
  compiled by Cargo. Wheels are built by maturin.
- Same module structure and names as the C++, Rust idioms inside (enums, `Result`, ownership).

Non-goals of the port itself: new features, parallelism, API changes, fixing C++ bugs (reproduce and log them),
website / V+V / wheel CI workflows. Worker threads came after it, see "Threads".

## Reference

- `../rust-port-cpp-ref`: untouched C++ checkout of the base commit; **read only**.
- `../rust-port-cpp-ref-build`: its build, with `stage/` and `.venv/`.
- `../rust-port-build`: venv and stage for the Rust build.

## Crates

| Crate (dir) | Contents |
|---|---|
| `cgal-glue` (`libcgal/`) | `cxx` bridge + C++ over CGAL. The only C++ left. No JuPedSim policy beyond what needs exact constructions. |
| `floorfield` (`libfloorfield/`) | existing crate; the `cxx` bridge goes, it becomes a plain Rust API |
| `simulator` (`libsimulator/`) | the core; `src/foo.rs` replaces the `src/foo.cpp` of the C++ version, which is deleted |
| `pyjupedsim` (`python_bindings_jupedsim/`) | PyO3 `cdylib`, module `jupedsim.pyjupedsim` |

One workspace `Cargo.toml` at the root, `edition = "2024"`, `Cargo.lock` committed.

## Where the line to CGAL runs

Rule: **anything that constructs points exactly (EPECK), or runs a CGAL algorithm, stays in CGAL,
verbatim, behind one coarse call. Everything else is Rust.** Verbatim matters: `to_double` of a lazy
exact number depends on its evaluation history, so rearranged code can round differently.

Glue (`cgal-glue`), all plain data across the bridge except one opaque mesh handle:
- `Surface` (opaque): `Surface_mesh` + AABB tree, built from vertices/triangles; exports halfedge
  tables; `first_hit_below`, `faces_on_vertical_line`; face normals; self intersections;
  connected components; face insertion that reports a rejected face.
- `ShortestPathTree` (opaque): sequence tree for one target; returns the traced simplices and
  evaluates a point on an edge. What to do with them (wall clearance) is Rust.
- exact polygon work: ring simplicity, winding, validity with holes, oriented side of two polygons,
  clipping an area, constrained triangulation, edge clearance (`box_intersection_d`).
- `visible_wall_parts`: the window recursion of `PortalBoundaryIndex` (EPECK arrangement and
  visibility). Collecting candidates and assembling the answer is Rust.

Rust side:
- `SurfaceMesh`: flat halfedge tables (points; per halfedge target, next, opposite, face; per face
  and per vertex one halfedge), same indices and same circulation order as CGAL. The straight walk,
  region split, region graph etc. run on these.
- Exact predicates (`orientation`, `do_intersect`, `coplanar`) use the `robust` crate. CGAL's EPICK
  predicates are exact too, so the signs agree. `do_intersect` follows CGAL's case analysis so that
  degenerate segments behave the same.
- Inexact constructions copy CGAL's formulas including operation order (read the vendored header).

Compile flags for the glue: C++20, `-ffp-contract=off`, `-frounding-math` (GCC), `NDEBUG`,
`CGAL_DISABLE_GMP`; MSVC `/fp:strict /fp:except- /bigobj /EHsc`. Same defines as the reference's
`compile_commands.json`.

## Core types

- `Error`: `Simulation | NotFound | InvalidValue | InvalidType | Internal` (each a `String`),
  `WrongStateType` (C++ `bad_variant_access`), `External(Box<dyn std::error::Error + Send + Sync>)`
  (carries a Python exception through the core unchanged). Message texts are identical to the C++.
- Doubles in messages: `fmt` prints the shortest round trip, with an exponent for exponents < -4 or
  >= 16 (`1e-05`, `1e+20`), `inf`, `nan`. Rust's `Display` differs; use `FmtDouble`.
- `Vector`, `Point`: `Copy` structs of two `f64`, distinct types as in C++.
- Ids: `AgentId`, `StageId`, `RouteId`, newtypes over `u64` from `unique_id!`, each with its own
  process-wide counter starting at 1. There is no invalid id: what may be absent is an `Option`.
- `RoutingTarget`: where an agent goes. Either a stage, with its route and destination, or the
  location the agent is steered to, so an agent on no route has no stage either.
- `Location`: `Copy`, `{geometry_id, xy, region, face, z}`. No pointer: methods that need the
  geometry take `&Geometry`. `geometry_id` comes from a process-wide counter (`belongs_to`).
- `Geometry`: immutable, shared as `Arc<Geometry>`.
- `RegionId`, `DestinationId`: indices into what holds one entry per region or destination, defined in
  `floorfield`. Many functions take one of each. Such tables are indexed with `table[region.0]`.
- Agents: `Vec<GenericAgent>`. The neighborhood grid stores **indices** into it, in the order the
  C++ stores pointers, so neighbor order is identical.
- `trait Model: Send + Sync`: what a model implements. It has an associated `State` and
  `compute_next_state(&self, current: &State, next: &mut State, step: &AgentStep<State>)
  -> Result<Vector>`, `check_model_constraint(&self, &State, &AgentView<State>) -> Result<()>` and
  `seed_agent_state(&mut self, &mut State) -> Result<()>`, named as in Python. No model casts a
  state, and none sees the enum of all states.
- `trait OperationalModel`: the same for states of any model, object safe. This is what the simulation
  holds. Every `Model` is one, by a blanket implementation that checks the types of the states.
  The model written in Python (`PythonModel`) implements it directly, as it is not `Clone`.
- `OperationalModelState` and `OperationalModelType`: enums with one variant per model, both
  from one table. `SocialForceModelState::of(&state)` gives the state of a model, or
  `Error::WrongStateType`. `CustomModel(CustomModelState)` holds `Arc<dyn CustomState>`
  (`Any + Display + Send + Sync`).
- `model_state!` declares the state of a model: fields, types, default values and printed names,
  once. Fields are printed in the order they are declared in.
- `trait NeighborStateMapper { fn map_to_current_state(&self, &OperationalModelState)
  -> Result<OperationalModelState> }`. `NeighborView::state` is borrowed or
  owned.
- `Workers`: the threads that help with a step, see "Threads".
- `AgentView<'a, S>` / `AgentStep<'a, S>`: borrow world, agent and the mapper. `S` is the type the
  states of neighbors have, by default `OperationalModelState`, i.e. any. The states are
  checked when neighbors are collected, and only of those the filter accepts. A neighbor of another
  model is an `Error::WrongStateType`; only the warp driver ignores them, as in C++.
  `other_agents_in_range` returns a `Result` because a mapper may fail.

## Re-entrancy

A Python model runs inside `iterate()` and may call reading entry points of the same simulation;
mutating ones raise `"{} is not allowed while {} is running"`. So `Simulation`'s methods take
`&self` and its parts live in `AtomicRefCell`s (a
`RefCell` that threads can share), borrowed for as short as possible. While models run, only
shared borrows are held; the next generation of agents is moved out of its cell. No `unsafe` for
this. In PyO3 the class is frozen, never borrowed mutably. Anything C++ allowed during a callback
that this makes an error is a deviation and goes in the log.

## Threads

**Workers.** `Simulation(worker_count=n)` lets up to `n` threads help the one that calls `iterate()`
with the operational step and the tactical one. Nothing else is parallel. Results do not depend on `n`,
bit for bit:

- In the operational step, an agent is computed from the current generation, which nobody changes
  meanwhile, and writes only to its own place in the next one. Every agent has its own random numbers.
- In the tactical step, the floor fields that are needed and not solved yet are solved first, each on one
  thread. Then the directions are looked up, which changes nothing, and handed to the agents one by one on
  the calling thread. It asks again for those that could not be found, so the first agent in order fails.
  Agents steered to a location are left to it, too: CGAL's shortest path trees are not `Sync`.
- The agents are divided by `Workers::try_for_each`. The calling thread starts alone, estimates the work
  from the first agents, and asks for as many workers as have at least 30 us to take off it. So small
  crowds are stepped as without workers, and there is no list of which model is slow.
- The agents are divided into 16 parts per thread. Threads take the next part when they are done with
  one. Parts are taken in order, so when one fails, all parts before it are computed.
- What agents log is kept by part. The calling thread hands it to the callbacks afterwards, part by
  part, up to the first agent that failed or panicked, and fails like that one.
- `supports_parallel_step` is false for models written in Python, also if they delegate to a built-in
  one, and the operational step is not divided then. So neighbor mappers never run on a worker. It is
  true for a `Model`, and false for what implements `OperationalModel` itself unless it says otherwise.
- The threads (rayon) are shared by all simulations with the same `n`, start when first needed and
  end with the last of these simulations. Nobody joins them, so a simulation can be dropped
  anywhere.
- They help one simulation at a time. One that finds them taken goes on alone, and looks again when it looks
  how much is left: waiting in a queue behind the work of others took up to a hundred times as long as
  the work itself.
- No worker ever logs, i.e. calls a callback, which may wait for the GIL that the calling thread holds. Code
  gets on a worker only through `Help::work_together`, which captures what it logs; the calling thread hands
  it on afterwards. Tracing remembers that writing failed, and reports it with the next event of a thread
  that does not capture, at the latest when the session ends.
- Whether workers get anything to do depends on how fast the machine is. Tests can make them do
  everything: `leave_all_to_workers`, in Python `pyjupedsim._leave_all_to_workers`.
- After a fork of the process the threads are gone; `process_was_forked` (from
  `os.register_at_fork`) lets the child start its own.

**Python threads.** The core never waits: a thread that uses a simulation in use gets an error. Long
calls release the GIL: `iterate()` unless the model is written in Python, `travel_times()`, building a
geometry, creating a simulation. Next to a thread that is busy with Python code, `iterate()` keeps it for
some iterations in between, see `GilShare`. Every simulation (and geometry builder) has a lock of its own
in the bindings, `Turns`, which does for it what the GIL did:

- Whoever calls into the simulator holds it. It is given in the order of arrival.
- It is given back while code of users runs, i.e. callbacks, models, mappers, the copying of a model in
  `fork()`, `__del__` of states, and taken again afterwards. All such code runs in `run_python`.
- Nobody waits for it with the GIL, and nobody holds two.

So there is no cycle to wait in, and whatever threads could or could not do from within a callback
when the GIL was held stays the same: reading works, changing is an error, joining them is safe.

What `reached_targets()` and `removed_agents()` of a Python simulation return spans several iterations. The
binding collects it (`Records`) in the same turn as the iteration or the new agent it comes from.

## Forks

`Simulation::fork` copies a simulation between two iterations. It is an entry point that must not be
re-entered, like those that change the simulation. Whatever has an effect on later iterations has to be
copied: a new field of `Simulation` has to appear in `fork_with`, which the compiler checks, and a
model has to be `Clone` without sharing anything that changes. Two things are shared: the geometry,
and the grids, speed fields and solved destinations of the floor field, which are behind `Arc`s and
replaced, not changed, when there is another owner. The shortest path trees are built anew.

A model written in Python is copied with `copy.deepcopy`, together with the states of all agents and
in one call, so that references between them stay. Sharing the model would be wrong without anybody
noticing: many have a random number generator as an attribute. The memo of `deepcopy` maps the old
simulation to the new one.

## Closing

`Simulation::close` drops the model and the agents, because those written in Python may refer to the Python
object of the simulation: a cycle through Rust that the garbage collector does not see. A simulation that is never
closed and has such a model is never freed.

## Floating point

Same operations in the same order. No `mul_add`, no "equivalent" rewrites, `powi`/`powf`/`hypot`
only where the C++ calls the matching libm function. `std::min/max/clamp` differ from `f64::min`
for NaN and -0.0: translate as comparisons (`if b < a {b} else {a}`). `fmod` is `%`. `boost`
random distributions and xoshiro128++ are ported by hand.

## Tracing

The Perfetto SDK (11 MB of C++) is replaced by a small Rust writer of the Perfetto protobuf format:
same categories, slice names and API.

## Type stubs

`pyjupedsim.pyi` is checked in, starting from what pybind11-stubgen made of the reference build.
`test_stubs.py` (mypy stubtest) checks it against the module.

## Verification

1. GTest suites ported to Rust tests, one file per C++ file, same test names in snake_case.
   Tests of C++-only mechanics are listed in the log, not silently dropped.
2. The Python test suite, unmodified.
3. `scripts/rust_port/golden.py`: scenarios covering every model, stairs, obstacles, routes,
   steering, speed fields, custom models; records the bits of every agent every step from both
   builds and compares them.
4. Randomized differential tests through the Python API (geometries, queries, error texts).
5. Review by agents that did not write the code.
