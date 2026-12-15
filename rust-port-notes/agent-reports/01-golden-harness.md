# Golden harness

Final report of a subagent of the port, unedited. Its brief follows the report.

The golden-trajectory harness is committed and the C++ reference is recorded. Recording twice with the C++ build and comparing gives 53 identical, 0 different, compare exit 0. The second run used `--jobs 3`, the first `--jobs 1`.

I did not run any Python tests beyond the harness itself. Ruff check and format pass.

**Files**
- Commit `295ed213a`, only my three files, with the pre-commit hook run from the rust-port-build venv. Nothing is pushed.
- `/Users/kkratz/workspaces/jps/worktrees/rust-port/scripts/rust_port/golden.py` holds the CLI, recorder and compare.
- `/Users/kkratz/workspaces/jps/worktrees/rust-port/scripts/rust_port/golden_scenarios.py` holds the scenarios and queries. I split it out because the combined file ran past 5000 lines; `golden.py` imports it.
- `/Users/kkratz/workspaces/jps/worktrees/rust-port/scripts/rust_port/README.md` is the short README.
- The C++ reference recording is `/Users/kkratz/workspaces/jps/worktrees/rust-port-golden/cpp.npz` (174 MB, outside the repo).

**Commands**
- `record --out F [--only NAME|glob|group ...] [--jobs N]` records the scenarios.
- `compare A B` reports each scenario as identical or the first differing iteration, agent and field, with both values, hex bits and ULP distance, the count of differing values and the max deviation. Exit code is 1 on any difference. `--common` and `--timings` are optional.
- `list` prints the scenarios.
- I also added `show F NAME` to print a query log readably.

**Recording**
- Per iteration and per agent: id relative to the scenario's first id, x/y/z, region, route orientation, leaving, route, current target, and every public numeric model-state field, all as exact float64 bits.
- Positions come again from `agent_locations()` every iteration. Reached-target and removal records, final agent count and elapsed time are stored too.
- Wall-clock per scenario (iterate time and total) is stored separately and never compared. `compare --timings` prints it.
- Query results and error type, bases, message and args go into a log with exact float encoding.

**Scenarios (53)**
- `model.<model>.<geometry>` (21): all seven models in a bottleneck, a corridor with five holes (non-default model parameters) and two floors with stairs and a pillar. About 30 agents each, parameters varied per agent, some at the edge of the allowed range.
- `steer.*` (5): around two corners, across floors, around a pillar, and rerouting between steering and a route.
- Routes and features (6): round-robin plus least-targeted, a waypoint loop with `first_target`, waypoints and exits with areas on several floors, default and custom speed fields changed and cleared mid-run, agents added and removed mid-run, and rerouting.
- `custom.*` (4): a pure Python model reading neighbors and walls, plus Python models delegating to motivation CFS, warp driver and anticipation velocity with neighbor state mapping and `seed_agent_state`.
- `large.*` (7): 1100 agents for 500 iterations per model (`warp` is 300 agents, 300 iterations), full state every 10th iteration and positions every iteration.
- `query.*` (10), all seeded:
  - `locations`: `Region.at` and `is_valid_location` near surface heights.
  - `routing_engine`: paths and orientations.
  - `agents_in_range_polygon`: agent range and polygon queries.
  - `step_view`: walls and neighbors seen by a custom model's step view.
  - `travel_times`: travel-time grids, speed fields and floor field options.
  - `geometry_build`: vertices, triangles and region ids of random geometries.
  - `errors.{geometry,models,simulation,custom_model}`: about 900 invalid inputs, error text recorded as given.

**Runtimes (C++, Apple Silicon)**
- A full record takes 81 s with `--jobs 1`, and 34 s with `--jobs 3`.
- The `large.*` scenarios take 1.3 to 3.5 s in iterate: cfsm 1.7, tordeux 1.6, motivation 1.8, anticipation 1.9, social force 1.3, gcfm 3.5, warp 1.8 (300 agents).
- The ordinary scenarios iterate in under 1 s each, so they are dominated by recording. Warp is the slowest model, about 24 s for 1100 agents, so I cut it to 300.

**Determinism and ids**
- Each scenario runs in its own child process, so the process-wide id counters start identically whatever else runs. A `--only` recording therefore compares identical to the same scenarios in the full recording.
- Error texts containing ids are stored raw, so the Rust build must start its id counters at the same values as the C++ build.
- The only normalization is `0x...` addresses in messages, which become `0xADDR`. Pybind's "Invoked with: <object at 0x…>" and reprs would otherwise differ between runs.
- I checked that `compare` flags a flipped ULP, a missing row, a changed final count and a tampered log entry.
- The harness itself is not nondeterministic.

**Surprising C++ behaviour**
- **Segfaults:** `Region.at("a", 1)` and `Region.at(None, 1)`, and `add_agent` with `radius=inf` in the social force and warp driver states. These inputs are skipped and listed in the README.
- **Hangs, never returning in useful time:** `agents_in_range(loc, d)` with `d = inf` or `d >= 1e6` (the search appears to cost roughly distance squared), and `step.no_geometry_between((1e9, 1e9))`.
- **Wrong answer:** `agents_in_range(loc, -1.0)` returns agents, because the distance is squared.
- **Social force crash:** 1100 agents at dt 0.02 raised `move_on_surface(): path hit a wall` after 436 iterations. The large social-force scenario uses dt 0.01.
- **Floor field errors:** `cell_size` 0.5 or 1.0 on some geometries fails at Simulation construction or `travel_times` with "some walkable cells could not be reached". `wall_influence_radius=0` is rejected as "must be positive". These are recorded as errors.
- **Mutation not caught:** a custom model that mutates its state in place is not detected; the mutation sticks and shows in the recorded states.
- **Ordering:** list order from `agents_in_range`, `walls_in_range` and similar is compared as returned. If the Rust build orders differently by design, that shows up as a difference.

---

## Brief

Build the golden-trajectory harness for a faithful, bit-identical Rust port of JuPedSim. Work in /Users/kkratz/workspaces/jps/worktrees/rust-port (branch rust-port). Read RUST-PORT-DESIGN.md (section Verification, Floating point) and CLAUDE.md there first. Reference C++ build: ../rust-port-cpp-ref-build (python: ../rust-port-cpp-ref-build/.venv/bin/python with PYTHONPATH=../rust-port-cpp-ref-build/stage:../rust-port-cpp-ref/python_modules/jupedsim_examples). It may still be running its own test suite for some minutes; only read from it. The Rust build will later expose the same Python API from a different stage directory, so the harness must only use the public Python API (python_modules/jupedsim/jupedsim) and be run once per build via PYTHONPATH.

Deliver scripts/rust_port/golden.py (argparse: `record --out FILE [--only NAME]`, `compare A B`, `list`) plus a short scripts/rust_port/README.md:
- Records per scenario and per iteration, for every agent: id, position x/y/z, orientation, and all numeric model-state fields, as exact bits (e.g. numpy uint64 views in a compressed .npz, or HDF5), plus reached-target/removal records and final agent count. Also wall-clock per scenario (stored separately, not compared) so it doubles as a benchmark.
- `compare` reports per scenario: identical, or the first differing iteration/agent/field with both values and the ULP distance, plus max deviation; exit code 1 on any difference.
- Scenarios (deterministic, fixed seeds; each a small function, total runtime of a record under ~5 min in C++): each of the seven built-in models (social force, generalized centrifugal force, collision free speed, Tordeux2016 variant, motivation CFS, anticipation velocity, warp driver) in (a) bottleneck, (b) corridor with obstacles/holes, (c) multi-floor geometry with stairs connectors via GeometryBuilder; direct steering (uses CGAL shortest paths) incl. across floors and around corners; routes with round-robin and least-targeted transitions; multi-area targets; custom speed fields and default speed fields; removal and adding of agents mid-run; rerouting; a Python custom model, and one delegating to a built-in model with neighbor state mapping (see python_modules/jupedsim/tests/test_model_delegation.py); a larger run (~1000+ agents, ~500 iterations) per fast model for benchmarks; parameters varied per agent so different code branches are hit. Look at python_modules/jupedsim/tests, examples/ and python_modules/jupedsim/jupedsim/scenarios for how things are built.
- Also a `queries` section: many randomized (seeded) API queries without simulation stepping: get_location / near z, agents_in_range, agents_in_polygon, line segments / walls seen by a custom model's step view, routing engine paths and orientations, travel times, floor field grids, geometry build results (vertices/triangles/regions), and error type + message text for many invalid inputs (normalize nothing).
Verify determinism: record twice with the C++ build, compare must say identical. Ids come from process-wide counters, so make the run order fixed and the recording with --only still comparable (store ids relative to the first id of the scenario).
Also run it for the record: store the C++ reference recording at ../rust-port-golden/cpp.npz (or similar; outside the repo, don't commit big files).

Style: ruff (config in pyproject.toml), SPDX header. Commit only your files (another agent works in the same tree on Cargo files and libsimulator; stage explicitly by path) with a concise subject and the final line `<attribution line>`; never push. Don't edit RUST-PORT-LOG.md. Report concisely: scenario list, runtimes, determinism result, anything nondeterministic or surprising in the C++ behaviour.
