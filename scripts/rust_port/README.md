# Golden-trajectory harness

`golden.py` records what a build of the `jupedsim` Python API does in a fixed set of
deterministic scenarios and compares two recordings bit by bit. It is the third step of the
verification plan in `RUST-PORT-DESIGN.md`: record once with the C++ build, once with the Rust
build, compare.

It uses only the public Python API (`python_modules/jupedsim/jupedsim`) plus numpy and
shapely. Which build is exercised is decided by `PYTHONPATH` alone:

```sh
# C++ reference build (python: ../rust-port-cpp-ref-build/.venv/bin/python)
PYTHONPATH=../rust-port-cpp-ref-build/stage:../rust-port-cpp-ref/python_modules/jupedsim_examples \
  python scripts/rust_port/golden.py record --out ../rust-port-golden/cpp.npz

# Rust build, same Python, other stage directory
PYTHONPATH=<rust stage>:... python scripts/rust_port/golden.py record --out ../rust-port-golden/rust.npz

python scripts/rust_port/golden.py compare ../rust-port-golden/cpp.npz ../rust-port-golden/rust.npz
```

| Command | Effect |
|---------|--------|
| `list` | scenarios with group and description |
| `record --out F [--only P ...] [--jobs N] [--worker-count N]` | run scenarios, with that many worker threads for each simulation (Rust build only), write `F` (`.npz`); `P` is a name, a glob or a group (`models`, `steering`, `routes`, `custom`, `large`, `queries`); exit 1 if a scenario raised or crashed (the file is written anyway) |
| `compare A B [--timings] [--common]` | per scenario `identical` or the first difference; exit 1 on any; `--common` skips scenarios missing in one file, e.g. after `--only`; `--timings` prints wall-clock |
| `show F NAME [--grep TEXT]` | print the query log of a scenario in readable form |

A full record takes about 80 s with the C++ build and writes about 170 MB. Keep recordings out
of the repository.

## What is recorded

Per scenario, from the public API only:

- Every iteration and every agent (sorted by id): position x/y/z, region id, route orientation,
  leaving flag, route id, current target (id, or the steered-to location), and every public
  numeric field of the model state (`dir()` of the state; nested dataclasses and built-in states
  of Python models are flattened). All as float64 bits (`uint64` views), also integers.
- The same positions every iteration via `agent_locations()`. In the `large.*` scenarios the full
  state is recorded every 10th iteration only (`stride`), positions every iteration.
- Per iteration: agent count and elapsed time. At the end: agent count, iteration count and
  elapsed time.
- Reached-target and removal records of every iteration, including those caused by adding an
  agent inside a target.
- A log of query results and error type, bases, message and args (`ctx.log`/`ctx.call`). Floats
  are stored as `float.hex`, arrays as raw bytes.
- Wall-clock per scenario (`time::NAME`: time spent in `Simulation.iterate`, and total). It is
  stored but never compared; `compare --timings` prints it, so a recording doubles as a
  benchmark. Run with `--jobs 1` (default) for meaningful numbers.
- A scenario that raises stores the exception text; the recording goes on.

## Scenarios (53)

- `model.<m>.<geometry>` (21): the seven models (`social_force`, `gcfm`, `cfsm`, `cfsm_tordeux`,
  `cfsm_motivation`, `anticipation`, `warp`) in a bottleneck, in a corridor with five holes
  (non-default model parameters), and on two floors joined by stairs with pillar holes. About 30
  agents with per-agent parameters from a seeded generator, some at the edge of the allowed range.
- `steer.*` (5): direct steering (CGAL shortest paths) around two corners, across floors over
  stairs, around a pillar; reroute from steering to a route and back.
- `route.*`, `target.multi_area`, `speedfield.custom_and_default`, `agents.add_remove`,
  `agents.reroute`: round-robin and least-targeted transitions over two routes, a waypoint loop
  with `first_target`, waypoints and exits with areas on several floors, default and custom speed
  fields set, changed and cleared mid-run (grids logged), agents added and removed mid-run, named
  agents, agents placed inside targets, rerouting.
- `custom.*` (4): a pure Python model reading neighbors and walls, and Python models delegating to
  `MotivationCFS`, `WarpDriver` and `AnticipationVelocity` with `with_neighbor_state_mapping`
  and `seed_agent_state`.
- `large.*` (7): 1100 agents for 500 iterations (`warp`: 300 agents, 300 iterations) in a hall
  with three obstacles and one exit, per model. They are the benchmarks.
- `query.*` (10), no or hardly any stepping, seeded random inputs: `Region.at` and
  `is_valid_location` near surfaces, the routing engine (paths, orientations), `agents_in_range`
  and `agents_in_polygon`, walls and neighbors seen by a Python model's step view, travel time grids
  and speed fields with several floor field options, random geometries (vertices, triangles,
  region ids, polygons), and four `query.errors.*` scenarios with a few hundred invalid inputs
  (geometry, model and state parameters, simulation, targets, routes, agents, Python model
  callbacks).

## Determinism

- Every scenario runs in a fresh child process. Agent, target and route ids come from
  process-wide counters, so this makes ids (also those in error messages) independent of which
  other scenarios run, e.g. with `--only`. Matrices store ids relative to the first id of the
  scenario; error texts store them as they are, so the Rust build has to start its counters at
  the same value.
- All random draws come from `np.random.RandomState` with fixed seeds, in a fixed order.
- Only normalization: `0x...` addresses in exception messages and strings (`<... object at
  0x...>`) become `0xADDR`.
- Order of lists returned by queries (`agents_in_range`, `walls_in_range`, ...) is compared as it
  comes; if the Rust build orders differently by design, that shows up as a difference to be
  judged.

## Inputs the C++ build cannot record

These crash or hang the C++ build and are therefore left out; see RUST-PORT-LOG.md for the
decision on what the Rust build does:

- `Region.at("a", 1)` / `at(None, 1)` (a non-number as x or y): segmentation fault.
- `add_agent` with `radius=inf` in `SocialForceModelState` and `WarpDriverModelState`:
  segmentation fault.
- `agents_in_range(location, d)` with `d = inf` or `d >= 1e6`, and
  `step.no_geometry_between((1e9, 1e9))`: does not return in useful time.
- `agents_in_range(location, -1.0)` returns agents (the distance is squared); it is recorded.

## Reading a difference

```
model.cfsm.obstacles  DIFFERENT
    agents: first difference at iteration 200, agent 0, field state.range_geometry_repulsion: A=... (0x...) B=... (0x...) ulp=3
    agents: 2 of 752875 values differ, in 2 rows and 2 fields (...); max abs deviation 2.2e-16, max ulp 3
```

Iteration is the simulation's iteration count after the step (0 is the state before the first
step), agent is the id relative to the first agent of the scenario, fields are named as in the
state. Other keys: `positions`, `iterations`, `events (reached/removed)`, `final`, `log`.

Adding a scenario: a function `fn(ctx)` registered with `@scenario(name, group, description)` in
`golden_scenarios.py`; create the simulation with `ctx.make_sim`, add agents, targets and routes with
`ctx.add_agent`, `ctx.add_target`, `ctx.add_route` (they fix the id base), step with
`ctx.iterate(n)`, log query results with `ctx.log(label, value)` or `ctx.call(label, fn, *args)`
(which also logs the exception). Keep every draw seeded and inside the function.

## Test vectors from the C++ core

`reference_vectors.sh`, `geometry_vectors.sh`, `model_vectors.sh` and `simulation_vectors.sh`
compile the `*_vectors.cpp` next to them against the C++ core and write the files in
`libsimulator/tests/data/`, which the Rust tests `*_vectors` compare with. This repository no
longer has the C++ core, so pass the build of the reference checkout:

```sh
bash scripts/rust_port/reference_vectors.sh ../rust-port-cpp-ref-build /tmp/reference_vectors.txt
```

With the default numbers the files are the committed ones.
