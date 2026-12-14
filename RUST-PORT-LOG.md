# Rust port: development log

What was done, why, and how it was checked. The design is in `RUST-PORT-DESIGN.md`.
Base: `upstream/master` @ 471f1ef12. Branches: `rust-port` (local) and `rust-port-ci` (same, pushed
to the owner's fork for CI). Started 2026-12-13.

## Result

**Is Rust viable for JuPedSim? Yes, technically.** Every comparison with the C++ is bit-identical outside
the deviations below: 53 recorded scenarios on x86 and arm64 Linux, Windows and macOS, and
thousands of random simulations on macOS and Linux. The Python API and its tests are unchanged
except for one list of pybind11 exceptions in `test_stubs.py`.

| | C++ | Rust |
|---|---|---|
| Core, lines | 12,700 | 13,800 (12,900 when ported, the rest is new features) |
| Bindings, lines | 3,900 | 5,700 + stubs, now written by hand (2,200) |
| CGAL glue, lines | – | 1,290 C++ and 700 Rust |
| Own tests of the core, lines | 7,800 | 13,900 |
| Build from scratch on this Mac | 2:03 min with tests | about 0:55 min |
| Wheels per system | 3 | 1 (abi3, 2.3 MB) |
| 1000 agents, built-in models, time per step | 1 | 0.46 (warp driver) to 0.65 (motivation) on one thread, 0.12 to 0.25 with 4 workers |

In favour: same structure as before, no `unsafe` outside the glue, crashes and hangs of the C++ are
errors now, one build command, behaviour that does not depend on the compiler (the last bits of the
results still depend on the system's math library, as before).

Against: C++ does not go away, since CGAL stays a runtime dependency. The bindings are larger and the
hardest code to read, because they imitate pybind11's behaviour. The own trace writer (1,100
lines) has to be maintained. At least one person has to know Rust and PyO3 well.

**Can an agent do it? Yes, with a reference to compare with.** One round of questions at the start, then about a day
without the owner; CI on the fork was allowed later. What made it work was the old version as an
oracle. What the agents got wrong and the checks found: traces kept in memory (review), twice as
many trace events (comparison), a process abort where the C++ raises `MemoryError` (independent
review), test data that only fits one math library (review and CI), a wrong line count in a report.
Agents do not judge whether the team wants to own this code.

| Agent | Model | Minutes |
|---|---|---|
| Foundation | opus | 38 |
| Golden harness | sonnet | 32 |
| Timing, tracing | sonnet | 11 |
| Models | opus | 28 |
| Geometry | opus | 56 |
| Simulation core | opus | 45 |
| Python bindings | opus | 77 |
| Removal of the C++ | sonnet | 33 |
| Independent review | opus | 18 |

The main session planned, reviewed, merged, checked everything again, and wrote the CI and the last
fixes.

**After the port** the code was improved, see "After the port: improvements": typed models with a guide for
new ones, no invalid ids, `fork()`, `worker_count`, `iterate()` without the GIL, property tests, a thread
sanitizer. The results are still those of the C++, bit for bit, with any number of workers.

**Open before this could be merged**

1. `cibuildwheel.yml` and `scripts/ci/gh_build_linux.sh` still expect the C++ build. `rust-port.yml`
   shows what replaces them.
2. The website and V+V workflows were not run.
3. Not tested: Intel Macs, free-threaded Python, the slow tests and the V+V notebooks outside this Mac (and
   there only 13 of the notebooks).
4. The random recordings can only be renewed with a build of the C++ version. At the first
   deliberate change of a model they have to become recordings of the Rust version.
5. Decisions for the owner: the inherited oddities C15, and whether the bindings may drop pybind11's exact behaviour to
   become simpler.

## Plan

| # | Task | Depends on | Who |
|---|------|-----------|-----|
| 1 | Foundation: workspace, primitives, errors, ids, CGAL glue build proof | – | opus, high |
| 2 | Golden trajectory harness against the C++ build | – | sonnet, medium |
| 3 | Geometry: glue, mesh tables, builder, region split, locations, boundary index | 1 | opus, high |
| 4 | Agents, agent view, seven built-in models | 1 | opus, medium |
| 5 | Routing, routes, stages, systems, simulation | 3, 4 | opus, high |
| 6 | Timing, tracing, logging | 1 | sonnet, medium |
| 7 | PyO3 bindings, stubs, custom Python models | 5, 6 | opus, high |
| 8 | Parity: Python tests, golden runs, differential fuzzing | 7 | opus, high |
| 9 | Remove the C++ core, maturin packaging, docs, remesh tool | 8 | sonnet, high |
| 10 | Independent review, fixes, benchmarks, final report | 9 | opus, high |

Parallel tasks work in their own git worktree on their own branch; the main session reviews and
merges them.

## Decisions

Questions asked before the start, and the answers:

| Question | Answer |
|---|---|
| What should the experiment tell? | Is Rust viable; can an agent do it |
| How close must trajectories be? | Bit-identical |
| End state? | C++ gone, maturin |
| Code structure? | Same structure, Rust idioms |

D1. **CGAL line.** Coarse calls around exact constructions, Rust for everything else. The September
study (`rust-port-feasibility.md`) expected two build-time calls; multi-floor geometry has since
made CGAL a runtime dependency (shortest paths, portal visibility, AABB tree), so the glue is larger
and permanent.

D2. **`Location` without a pointer.** It carries a geometry id; methods take `&Geometry`. Keeps it
`Copy` and avoids a reference count update per agent copy.

D3. **`RefCell`s inside `Simulation`** (later `AtomicRefCell`s, so that threads can share it) instead of `&mut self`, because Python models may read the
simulation while it iterates.

D4. **Perfetto SDK replaced** by a small Rust writer. 11 MB of C++ for begin/end events did not seem
worth a second C++ dependency.

D7. **One abi3 wheel** per platform (`cp312-abi3`) instead of one per Python version. Costs up to 7 % in
call-heavy Python code, per the agent.

D5. **Stubs checked in** rather than generated: pybind11-stubgen cannot type PyO3 signatures.

## Deviations from the C++

| # | Deviation | Why |
|---|---|---|
| V1 | Changing an agent from inside a callback of a running step fails with `SimulationError`; the C++ allows it. From Python only a log callback that sets `sim.agent(id).state.x` while a built-in model logs can do this; custom models get read-only wrappers in both versions | the models borrow the agents while they run; allowing it would cost a cell per agent in the hot loops |
| V2 | A vertical mesh face under a query is an error; in C++ undefined behaviour | no null dereference in Rust |
| V3 | Overloads got names: `no_geometry_along`, `reroute_to_stage`, `add_steered_agent`, ... | Rust has no overloading (core only, Python unchanged) |
| V4 | Own Perfetto trace writer: no 8 MB ring buffer that drops events, threads and process are named, thread ids are not those of the OS | replaces the Perfetto SDK; same categories, slices and temp file handling |
| V5 | Non-finite input to wall queries and `no_geometry_*` is `InvalidValue`. The C++ crashes (+inf wall distance), hangs (infinite ways) or answers arbitrarily (NaN ways) | crashes and hangs are not reproduced. A model that asks with NaN now gets an error where the C++ mostly returned a bool |
| V6 | Warp driver stepping with negative `num_samples` (only without the constraint check) gives `InvalidValue`; C++ throws `std::length_error` | no equivalent exception |
| V7 | Long walls exactly on a multiple of 4 m stay closed. In the C++ they lose a grid cell, from 60 m of length on Linux, 124 m on Windows, 508 m on macOS, see C10 | the C++ result is undefined behaviour and depends on the standard library |
| V8 | `no_geometry_*` with huge finite ways (1e9) answers at once; the C++ practically hangs, see C5 | not worth reproducing |
| V9 | `interior_point` in `libfloorfield` no longer uses `geo`'s sweep, see C13 | per the agent the same point bit for bit on 33.6 million random polygons, except where `geo` fails. The second review repeated it on 200,000 others: `geo` hung on 5, panicked on 47, and 3 gave another point: two self-touching polygons and one with a coordinate -0.0, for which `geo` returns a corner instead of an interior point |
| V10 | Wrong arguments: same exception type as before, other text (pybind11's lists the C++ signatures, ours says what was expected). Also other texts for classes without constructor and for a model that was already used | the texts are pybind11's |
| V11 | Other exception types in corner cases: `radius=nan` in the states of social force and warp driver gives `InvalidValueError` (C++: `SimulationError`, `JupedsimInternalError`), see V5; `compute_next_state(state, None)` `InvalidTypeError`, a `TypeError`; `region(2**70)` and surrogate names `NotFoundError` (C++: `RuntimeError`); a transition description of the wrong type `TypeError` (C++: `RuntimeError`); `BoundaryIndex.query` with a location of another geometry `InvalidValueError`; using a model from its own neighbour mapper `SimulationError` | more precise, or no equivalent |
| V12 | A forgotten `super().__init__()` is reported at first use, not at construction; `set_*_callback(None)` clears the callback (C++: later logging fails) | PyO3 |
| V13 | `test_stubs.py` lost its list of 13 `__init__` exceptions, which were about pybind11's inherited constructor. The only change to an existing test | unused entries count as errors |
| V14 | Trace events of lambdas are called `Simulation::agent`, not `auto Simulation::agent(GenericAgent::ID)::(anonymous class)::...` | the C++ name is an accident of the macro |
| V15 | Target areas with coordinates beyond 1e300 are `InvalidValue`. In both versions CGAL crashed with 1e308 | a crash is not reproduced |
| V16 | `MemoryError` for a region too large for the memory has another text | Rust would end the process; the two allocations whose size the input decides are checked |
| V17 | Small differences found by the second review: ordering two `Region`s raises `TypeError` from methods that now exist; the Python `Geometry` lives as long as its simulation; no Perfetto messages on stderr; a trace file grows by about 520 bytes per iteration without limit (see V4) | PyO3, own trace writer |
| V18 | The grid of walls puts a segment into all cells it could touch, with a margin of 1 um, instead of computing and sorting its crossings with the grid lines. `intersects_any` is now the same as testing all walls, so C10 and C17 are gone for good | simpler, 600 lines less with tests, and no list to sort for each line of sight. Other results cannot change: the test of a wall itself is exact |

C++ tests not ported, because they test C++ mechanics only: the static asserts of `kernel.hpp` and
`CgalAccessorsExposeStorage`, the move half of `UniqueId.CanBeMovedAndCopied`,
`DoesNotSwallowArbitraryTypesImplicitly`, the `to_string`/address fallbacks of `format_any`.

## C++ findings

Bugs or oddities in the original, reproduced on purpose unless stated otherwise. "Confirmed" means
the main session reproduced it; the others are as reported by the harness agent.

| # | Finding | In Rust |
|---|---|---|
| C1 | `Region.at("a", 1)` and `Region.at(None, 1)` crash the interpreter with a segfault (first one confirmed) | must raise instead; a crash is not reproduced |
| C2 | `add_agent` with `radius=inf` segfaults for social force and warp driver: these have no upper bound on the radius, and CGAL's `Surface_sweep_2` dereferences null for an infinite wall query | must raise instead, see V5 |
| C3 | `agents_in_range(loc, d)` practically hangs for `d` >= 1e6: it visits every grid cell in range. For `inf` and 1e300 it returns `[]` after about 40 s, because the number of cells overflows | answers at once, with the agents in range |
| C4 | `agents_in_range(loc, -1.0)` returns agents, as the distance is squared | reproduced |
| C5 | `step.no_geometry_between((1e9, 1e9))` does not return in useful time | answers at once, see V8 |
| C7 | `LineSegment::lot_point` is declared but not defined; `NeighborhoodSearch::remove_agent` is unused | dropped |
| C8 | Social force and warp driver accept `radius = NaN`, as every comparison is false | reproduced |
| C9 | GCFM (often) and social force (once) can compute a NaN movement, mostly with overlapping agents; the next step fails with "point (nan, nan) is outside the bounding box". Cause not traced | reproduced |
| C10 | `cells_from_line_segment` computes 0/0 for a wall exactly on a grid line (multiple of 4 m) and passes the NaN to `std::sort`: undefined behaviour. With libc++, long walls lose a cell and `no_geometry_between` sees through 4 m of them (confirmed from Python: obstacle x 40..44, y 20..560, seen through at y 288..291). Where it starts depends on the sort function: 508 m on macOS, **60 m on Linux (GCC 13 and 15), 124 m on Windows**, measured in CI. Details below the table. The same calculation is in v1.4.3, its effect there was not shown | fixed, see V7 |
| C11 | `no_geometry_between(a, b)` is not symmetric for about 2 % of random pairs | reproduced |
| C12 | `mesh.add_face(mesh_vertex(..), mesh_vertex(..), mesh_vertex(..))` depends on the unspecified evaluation order of arguments, so vertex numbers depend on the compiler | follows clang. Confirmed in CI: GCC on x86 and MSVC number some vertices differently, same triangles otherwise |
| C13 | Adding a stage can hang forever or abort the process, if its area covers no cell centre of the floor field: `geo`'s `interior_point` does not return for some ordinary triangles and panics for some flat ones. Hang confirmed from Python: region (-4.96, -4.96)..(5, 5), `Exit` with (0, 0.44435185470512906), (0, 0), (0.14866421279209452, 0). Not in v1.4.3, which has no floor field | fixed, see V9 |
| C14 | Infinite or NaN `force_distance` and NaN `radius` (social force, warp driver) are accepted and reach the wall queries as `0 * inf`. The result depends on compiler and processor: with `force_distance=inf` the C++ moves the agent differently on arm64 Linux (GCC 13) than on x86 Linux, Windows and macOS. Cause read from the code, not debugged | error for non-finite queries (V5), otherwise one result on all systems tested |
| C15 | Found by the review, same in both versions: `dt` is not checked, a negative one walks agents backwards; if a step fails, agents already marked for removal are gone but not in `removed_agents()`; a cycle simulation, Python model, simulation is never freed; a model is used up even if the constructor of `Simulation` fails | reproduced |
| C16 | Two tests in `test_vv_runner.py` (`test_executed_copies_are_stripped`, `test_path_left_in_record_is_error`) fail on Windows, with the C++ version too: they expect POSIX paths | not run on Windows in CI |
| C17 | `SegmentGrid::intersects_any` misses a wall that runs at a slant exactly through a corner of the grid (both coordinates multiples of 4 m), if the way leads through exactly that point: rounding makes the cells of wall and way differ. Found by a property test, confirmed with the C++: 1.5 % of 750,000 constructed crossings. A way a little beside the corner is found. Irrelevant for agents at arbitrary places | fixed later, see V18 |
| C6 | Social force, 1100 agents, dt 0.02: `move_on_surface(): path hit a wall` after 436 iterations | reproduced (same error, same iteration) |

**C10 in detail.** A bug of the C++, not of the port: shown with the untouched reference build. For a wall at
x = 40, the code that looks for crossings with the grid lines computes 0/0 and adds the point (40, NaN).
All real points stay in order, but with more than 16 points (GNU; 128 with libc++) `std::sort`
moves the NaN between two of them. The cell between these two is found as the midpoint of
neighbours, so exactly this one cell is lost. Without the division nothing is lost.

Only `SegmentGrid::_grid` is wrong, and only `intersects_any` reads it. The list of walls, the
approximate grid, `walls_in_range`, and the movement over the mesh are right, so nobody walks through a wall.
The error goes one way: `no_geometry_between` and `agents_in_range` may say "free" where a wall is.

- Seeing across a wall needs both faces on multiples of 4 m, i.e. 4 m of thickness.
- A way that ends in the wall needs only one face. The warp driver checks its detour step like this. At
  the gap it steps into a thin wall and `iterate()` fails with "path hit a wall" (reproduced with a
  520 m wall, dt 0.1, speed 6 m/s; not with dt 0.05 and 1.4 m/s from the same place).

The port never had the bug (V7). Both versions now have the same test for it. The fix for the C++ is on the
local branch `fix-gaps-in-long-walls`, based on `upstream/master`; with it, V7 is no deviation any more.

## Journal

### 2026-12-13
- Read the September feasibility study, the core, the CGAL-dependent code and the bindings.
- Created this worktree and a detached reference worktree `rust-port-cpp-ref` of the same commit.
- Reference build passes its own suite: 1407 Python tests (70 `slow` ones deselected by default),
  74 `floorfield` tests, and the GTest suite. This is the bar for the Rust build.
- Harness done (`scripts/rust_port/`, sonnet, 32 min, 321k tokens): 53 scenarios, each in its own
  process so that the id counters agree. The agent recorded the C++ build twice with identical
  results. Checked independently: 36 scenarios (models, steering, queries) recorded again and
  compared, all identical.
- Reference recording: `../rust-port-golden/cpp.npz`, not in the repository.
- Foundation done (opus, 38 min, 133 tool calls): workspace, `cgal-glue` with the mesh, all primitives,
  predicates, random numbers, agents, agent view, stages, decision systems; skeletons with real
  signatures for the rest. Checked independently: 186 tests pass, 35 are ignored because they need
  geometry or models; clippy and fmt clean. Primitives agree bit for bit with the C++ on generated
  vectors (fixture committed; a 364 MB run by the agent found one tie-rounding difference between
  Rust's and {fmt}'s shortest doubles, fixed).
- Started in parallel, each in its own worktree: geometry, models, timing/tracing.
- Timing and tracing merged (sonnet, 11 min in two rounds). The first version kept the whole trace in
  memory, so a long traced run could have used up all memory; sent back, it now streams to a temp file
  like the C++. Reviewed and checked independently after the merge: 221 tests pass, 35 ignored, clippy
  clean.
  Perfetto's trace processor reads the Rust trace without errors. Still open: the Rust trace came
  from a small generator, so a trace of a real simulation has to be compared with the C++ once the
  simulation is ported (task 8).
- Models merged (opus, 28 min). Per the agent: the C++ logged 9.2 million geometry queries with their
  answers, the Rust asked the same ones in the same order and gave 465,988 identical results
  (steps, constraint checks, errors). Not covered there: several floors, neighbours seen through a
  state mapper. Checked by the main session: one model line by line, the shared changes, all tests
  after the merge. The committed fixture needs the geometry and stays ignored until then.
- Speed of the models without geometry, 400 agents, per the agent: Rust is 2 to 18 % slower than
  the C++. To be looked at in task 10.
- Geometry merged (opus, 56 min). The main session resolved one conflict in `libsimulator/Cargo.toml`
  and removed the last `#[ignore]`s: 433 tests pass, none ignored, clippy clean.
- Repeated independently with new recordings of the C++ build: 2,500 random geometries (seeds not used
  by the agent) and 100 parts per model with 40 agents and 25 steps on real geometry. All identical
  under the exclusions the generators mark (C10, non-finite input).
- Decision D6: for C10 the wall stays closed. Reproducing the gap would mean porting the sort of one
  standard library.
- CGAL glue so far: 1263 lines of C++ incl. headers. `unsafe` in Rust: the cxx bridges and four
  `Send`/`Sync` impls for the handles.
- Geometry speed, per the agent: between 45 % faster (`no_geometry_*`) and 10 % slower (walls in range).
- Simulation core done (opus, 45 min): simulation, routes, floor field routing, all remaining GTest
  suites. 536 tests pass, none ignored. 5 of 368 C++ tests have no counterpart; they test CGAL or C++
  language mechanics (`WriteMesh`, `DoesNotSwallowArbitraryTypesImplicitly`,
  `FormatsPayloadWithToString`, `PolygonConvertsVerbatim`, `CgalAccessorsExposeStorage`).
- Whole simulations, random scenarios: the agent compared 18,000. Repeated independently with 3,000
  other seeds, 1.33 million results, all identical. The recording stops when the C++ hangs (C13, twice
  in 3,000) and has to be resumed after that scenario; the rest of such a scenario is not compared.
- Speed of whole simulations with 1000 agents on one thread, per the agent: Rust needs 12 % (social
  force) to 29 % (warp driver) less time than the C++. To be measured again in task 10.
- Python bindings done (opus, 77 min, 180 tool calls, 305k tokens): 4,900 lines, `unsafe` forbidden,
  maturin builds the package. Checked by the main session on the final build:
  - 1433 regular Python tests pass (1407 old, 26 new), after the change in V13.
  - The 70 slow tests pass; run on the build before the trace fix below.
  - Golden scenarios: 45 of 53 identical. `compare` stops at the first difference, so all stored
    arrays and log entries were compared as well: every trajectory is identical; the other 8
    scenarios differ only in error texts and types (V10, V11) and non-finite wall queries (V5).
  - Traces of real simulations: the bindings looked agents up again for every property, which is
    needed for their safety but showed up as twice as many `Simulation::agent` events. Fixed by the
    main session. Eight short runs now have the same events in the same order and nesting (one of
    them records none). Three long ones agree up to where the C++ buffer is full.
- Only per the agent: 10 documentation notebooks and 12 of 13 sampled V+V notebooks give the same
  results (`rimea-4` exceeded its time limit in both builds, the others were not run); no leaks;
  375,000 hostile calls without crash; `iterate` from Python 4 to 5 % faster, custom models 23 to
  76 % faster, reading all attributes of a `TravelTimeGrid` 65 % slower (a copy that avoids
  `unsafe`).
- Not tested at all: Linux, Windows, Python 3.12 and 3.13, free-threaded Python.
- C++ removed (sonnet, 33 min, 172 tool calls, 132k tokens): 25,000 lines of C++ and CMake, five
  submodules and Perfetto. Left: the glue (18 files, 2,414 lines) and the generators of test vectors
  in `scripts/rust_port`, which compile against a build of the old version. (Counted again later: 1,289 lines of C++ in the glue.) Not ported, as nothing
  uses them: `tools/remesh.cpp` and two micro-benchmarks of `LineSegment::dist_to`. CMake remains for
  the website. Checked by the main session: list of deleted files, changes to the glue (includes and
  a build hint only), 536 Rust tests, 1433 Python tests, golden scenarios.
- No longer works, left as follow-up: `scripts/ci/gh_build_linux.sh` and with it the job "Run tests"
  of `cibuildwheel.yml`, whose matrix also builds the same abi3 wheel three times per system.
- The owner allowed CI on the fork. Branch `rust-port-ci`, workflow `rust-port.yml`, publishes
  nothing. On each system it builds the C++ version too and compares the golden scenarios with
  `scripts/rust_port/check_parity.py`, which fails on anything but the deviations listed here. Tried
  with one flipped bit: found.
- First result of CI: all trajectories identical on x86 Linux (GCC 15.2), arm64 Linux (GCC 13.3),
  Windows (MSVC 19.52) and macOS. The C++ itself gives different bits on different systems, the Rust
  follows it on each. New: C14, and C12 confirmed.
- The test vectors in `libsimulator/tests/data` were recorded on an arm64 Mac and are only valid
  there, because of the math library. Elsewhere these four tests are ignored; CI records on Linux.
- The C++ aborted on Linux while recording random simulations: C13 again, as a panic in the destructor
  of `geo`.
- Python 3.12 and 3.13 on this Mac, same wheel: all 1433 regular tests pass.
- Independent review (opus, 18 min, 121 tool calls, 132k tokens; knew the log, not my opinion): no wrong
  result, no unsound `unsafe`. Reproduced and fixed: V15, V16. Also fixed: the build now fails if
  CGAL is configured without threads, which `Sync` relies on; dead functions; leftover wording.
  Not changed: `OperationalDecisionSystem::run` and `AgentGenerations::step` are only called by the
  ported tests; some more `pub` functions as well, as in the C++. New: C15.
- CI complete: Rust tests, clippy and wheels on x86 and arm64 Linux and Windows; 1437 Python tests on
  both Linux systems with 3.12, 3.13 and 3.14; on Windows all but the two of C16; source
  distribution. Linux with C++ built by Clang, random inputs: 557 geometries, 50 parts per model and 2,000
  simulations, all identical. The C++ aborted or hung in 2 of those (C13).
- GitHub had no arm64 macOS runner free for most jobs; one golden comparison ran there and was
  identical. Everything else on macOS was checked on the owner's Mac.
- Benchmark repeated by the main session: seven alternating runs, 1000 agents in a hall with nine pillars,
  200 steps. Median time Rust / C++: collision free speed 0.81, Tordeux 0.82, motivation 0.84,
  anticipation 0.81, social force 0.83, centrifugal force 0.73, warp driver 0.68. Set-up 0.94 to 0.99.

### Performance, parts that were slower than the C++
Whole simulations had been faster, but parts were not. Measured with instructions and cycles
(`/usr/bin/time -l`), since the machine was busy. Built for this: a benchmark of the models on real
geometry, 400 agents 0.6 m apart. The one of the first day used a stand-in geometry for the Rust.

- **Models alone: 22 to 26 % slower** (centrifugal force 10 %, warp driver 19 % faster). One cause:
  `other_agents_in_range_if` grew its `Vec` from empty, and on macOS `realloc` costs more than what the
  C++ does. With room for 64 neighbors at once the models need 0.99 to 1.06 of the cycles of the C++,
  0.8 in a crowd half as dense. Inlining `clearance` was tried as well and changed nothing.
  The C++ does not reserve either and might gain from it, too (not tried).
- Whole simulations, 1000 agents, cycles per step, Rust / C++ before and after: collision free speed 0.83,
  0.72; Tordeux 0.82, 0.72; motivation 0.85, 0.76; anticipation 0.81, 0.70; social force 0.83, 0.74;
  centrifugal force 0.73, 0.66; warp driver 0.69, 0.67.
- **`TravelTimeGrid.directions`**: 73 to 58 us for 305 x 305 cells (C++ 45). What is left is mostly the zeroing of
  the array (not measured), which only `unsafe` could avoid. The other attributes are level.
- **`walls_in_range`: 11 % slower, not changed.** Built-in models only call it when an agent is added. Over 40 % of
  its time goes, in both versions, into looking up unwind tables for exceptions: CGAL throws 1.3 times per query when
  interval arithmetic cannot decide, mostly on walls parallel to an axis, and then computes exactly.
  This part costs more in the Rust build and explains nearly all of the difference. Avoiding it would mean to patch or replace
  CGAL's visibility, for both versions. The share may be smaller on Linux, which looks these tables up differently
  (not measured).
- Checked after the changes: 538 Rust tests, 1437 Python tests, golden scenarios identical.

### Second review (fable, 42 min, 197 tool calls, 344k tokens)
Of the whole port, asked for by the owner. No defect in behaviour. What it criticised and what became of it:

- `check_parity.py` compared only the type of errors, not texts and base classes. True. Now it compares both,
  except for `TypeError`s about arguments (V10) and three listed entries. Applied to the recordings of all four
  systems it found two more differences, both of V10. So nothing was hidden.
- The workflow would not have run on master. Triggers added. It still has no macOS wheel, for lack of runners.
- The random recordings are only compared on arm64 Macs. Unchanged, see open point 4: once the comparison with
  the C++ is no longer wanted, each system should get a recording of the Rust version.
- An exception in two predicates of the glue would have ended the process. Nobody found an input that
  causes one. Now it would be a Python exception.
- `geometry_vectors.rs` skipped whatever the C++ side marked. Now only the one expected mark is allowed.
- Corrected above: V7, V9, C3. New: V17.

### What else Rust offers here (fable, 37 min, 173 tool calls, 239k tokens)
An exploration with prototypes, asked for by the owner. Nothing of it is in this branch. The patches are in
`../rust-port-prototypes`.

- **Parallel stepping** (rayon, 142 lines, no new `unsafe`): checked again on the state after the
  performance work. Golden scenarios identical to the C++ with 1 and with 8 threads. 1000 agents, 4
  performance cores: 2.5 times as fast on 4 threads for collision free speed, 2.2 social force, 2.8 centrifugal
  force, 3.5 warp driver. With 30 agents it is 2 to 3 times slower (per the agent), so it needs a threshold. The C++ draft
  PR #1734 has nearly the same design; what Rust adds is that the compiler rejects data races.
- **Releasing the GIL** in `iterate`: 4 simulations on 4 Python threads took a third of the time (per the agent).
- **Models with a typed state, state as one table** (`Model` trait, `model_state!`): two models converted, no
  casts in the model any more, a state of 16 lines instead of 50. Golden scenarios identical.
- **Generated stubs**: PyO3 cannot do it well enough yet (80 incomplete types, no default values).
- Not tried: enum instead of `INVALID` ids, fork and snapshot of a simulation.
- Not worth it, per the agent: newtypes for units, SIMD (changes results), replacing CGAL piece by piece, WebAssembly, Miri.

## After the port: improvements

The owner asked to realise the improvements on this branch without supervision, and then the
parallelisation. Rules that stay: bit-identical results, existing Python API and its tests unchanged;
additions are allowed. Decisions are the main session's; each can be reverted on its own.

| # | Step | Who | Depends on |
|---|---|---|---|
| I1 | Models with a typed state, states as one table, guide for new models | opus, high | – |
| I2 | Enum instead of `INVALID` ids, newtypes for region and destination indices | opus, high | – |
| I3 | Checks: overflow and debug assertions, `forbid(unsafe_code)`, property tests, licences and advisories | sonnet, high | – |
| I4 | The state table also drives Python class and stub, if that works without changing behaviour | opus, high | I1 |
| I5 | `fork()`: an independent copy of a running simulation | opus, high | I1, I2 |
| P1 | Agents stepped in parallel, with a threshold | opus, high | I1–I5 |
| P2 | `iterate()` releases the GIL | opus, high | P1 |
| P3 | Floor fields solved in parallel, parallel tactical step, if measurements justify it | opus, high | P1 |
| P4 | Thread sanitizer in CI | sonnet, high | P1 |
| F | Independent review, measurements, log | fable; main session | all |

D8. **Ids stay unique in the process**, not per simulation. With ids per simulation, `sim.agent(17)` with an
id of another simulation would return some agent, where it raises `NotFoundError` today.

D9. **Parallel stepping is off by default.** Sweeps already run one process per core, and would be slowed down by
more threads than cores. The setting will be called `worker_count` as in the C++ draft PR #1734, so that
both could have the same API.

D10. **I4 is not done.** Generating the Python class of a state from the simulator's table needs a procedural macro,
since PyO3 wants the signature as a literal, and the docstrings would move into the core. For seven small states
this is harder to understand than the repetition, and `test_stubs.py` and `test_model_defaults.py` catch what does
not match.

### Journal of the improvements

**I2, no invalid states** (opus, 27 min). `RoutingTarget` is either a stage with its route or a location, so
"neither a route nor a location to go to" cannot be written any more, nor is there an `INVALID` id.
`RegionId`, `DestinationId` and `RingEdge` instead of bare numbers. The agent takes 288 instead of 304 bytes. One test
became meaningless. 1,000 new random simulations against the C++: identical.

**I3, checks** (sonnet, 52 min). `unsafe` is forbidden in core and floor field. Property tests for grid, walls,
polygons, builder, numbers and whole simulations; each was shown to fail when the code is broken. A test profile
with overflow checks and debug assertions, in CI as well. Licences and advisories with cargo-deny. `expect` and `panic`
are lint errors in the core, which at once found two that I2 had added. Found: C17, and that a region of
100 km needs 5 GB for its clearance field (both versions, see V16).

**Neighborhood search** (main session). Every step of every agent loaded the 304 bytes of all agents around
it to read two numbers. The grid now holds the positions, sorted by column, row and index, so the order of neighbors and
with it the results stay the same. One sorted list replaces hash table and the special case for huge radii. Whole
simulations with 1000 agents need 3 to 12 % fewer instructions, the models alone 13 to 18 % fewer cycles.
The C++ draft PR #1730 has the same idea but another order of the cells, so its results differ in the last bits.

**I1, typed models** (opus, 69 min). A model implements `Model` with its own type of state and contains no casts; the
states of neighbors are checked where they are collected. A state is a table, 16 lines instead of 49 for the
social force model. "How to add an operational model" in CONTRIBUTING.md goes with an example model that is compiled and
tested. Allowed ranges did not go into the table: their order differs from that of the fields, and one
bound depends on another field. On the way, sharing code between two branches of the neighbor loop cost up to 16 % more cycles
although it took fewer instructions; a comment warns about it.

State after I1, I2, I3 and the neighborhood search, measured on a quiet machine: 0.60 (centrifugal force) to 0.67
(motivation) of the cycles of the C++ per step, 1000 agents, one thread. 565 Rust tests, 1437 Python
tests, golden scenarios identical.

**Second round of performance** (main session), cycles per step of whole simulations, 1000 agents:

- Clearance: every "can I see this neighbor" looked up again how far the agent is from the next wall. Kept in the view now:
  3 to 9 % fewer instructions.
- Warp driver: 0.62 to 0.45 of the C++. Per pair of neighbor and sample it computed divisions and rotations that depend on only one
  of the two. The C++ has two TODOs about it. Same operations in the same order, 570,000 recorded results identical.
- Grid of walls, see V18: no change for the light models, 6 % fewer instructions for the warp driver. A property test found a
  division by zero for vertical walls in the second version of it within seconds; the 53 scenarios had not been run with it.

**I5, `fork()`** (opus, 33 min). `Simulation.fork()` gives an independent copy that goes on bit for bit like the original.
Floor fields are shared until one of the two changes them, so a fork takes 0.04 ms with 1000 agents and 4 million
cells (per the agent; two forks of 144 agents 0.07 ms in a test of the main session). A Python model and its states are copied with
`copy.deepcopy`: sharing them went wrong silently for models with a random generator of their own. Ids stay, see D8.
The structs are copied field by field, so a new field that is forgotten does not compile. Compared after every step with a
simulation that was never forked, for all built-in models. New in the Python API: `fork()`, and `copy.deepcopy` of
built-in models, states, geometries, regions and locations. The documentation has a recipe.

**P1 and P2, threads** (opus, 75 min). `Simulation(worker_count=n)`: up to n threads help the calling one with the operational
step. Off by default (D9). The calling thread begins alone, measures, and asks for one helper per 30 us of work
that is left, so small crowds do not get slower, whatever the model. One pool of threads per number, shared by all
simulations. `iterate()` releases the GIL. In its place each simulation has a lock of its own, which is
given back whenever code of the user runs; nobody waits for it while holding the GIL. Surprise: next to a busy Python
thread, getting the GIL back takes 5 ms each time, which made short iterations 50 times slower; a simulation now
keeps the GIL for as long as it had to wait for it.

Per the agent, operational step / whole iteration, against no workers: collision free speed with 1000 agents 2.8 / 2.2
times as fast with 4 workers, warp driver 3.8 / 3.7, with 8 workers 4.6 / 4.4; 30 agents of the light model unchanged.
Four simulations in four Python threads: 3.4 to 3.7 times the throughput of before.

Checked by the main session: the code of pool and locks read line by line; golden scenarios identical to the C++ with
0, 3 and 8 workers; 194 rounds of four simulations in threads (1 to 8 workers, 15 to 400 agents, four models)
while two other threads read and forked them: all as without threads, bit for bit, no hang. 1510 Python tests.
Known and accepted: lists of reached targets read by another thread during an iteration may be empty; `add_agent` keeps
the GIL; free-threaded Python is untested.

**P4, thread sanitizer** (sonnet, 55 min). `scripts/ci/tsan.sh` and a CI job run the simulator's unit tests and the tests of
the mesh with Rust, its standard library and the C++ glue instrumented. New tests let several threads be the first to use a
mesh, which is when CGAL builds its search tree. No race found. The setup finds races: a counter without a lock in Rust, one in the
glue, and CGAL without its mutex were all reported. Not covered: the bindings.

CI: the comparison of random simulations twice lost its machine. The C++ takes over 1 GB within seconds when it hangs (C13);
its memory is limited now.

**P3, the rest of an iteration** (opus, 65 min). Per the agent, on a machine that was not quiet:

- Floor field solver: sweeps only rows that can still change. A row whose last sweep changed nothing and whose neighbors have not changed since
  would not change now either, so the result is the same. 0.4 to 0.6 of the time on one thread; several targets are solved by several
  workers: 16 targets in a hall of 200 m 1200 to 192 ms with 4 workers.
- Steered agents: only the path tree of the last location was kept, as in the C++, so with several locations it was built anew for almost
  every agent and step. All are kept now, at most about 300 MB: 1000 agents to 1000 places 39 to 2.6 ms per iteration.
- The neighborhood grid sorts only the agents that changed their cell.
- Workers also look up the directions. Whole iteration of the light model with 4 workers against none: 2.7 times as fast with 1000
  agents (2.3 before), 3.5 with 20,000 (2.3 before).
- Left: steered agents on workers (CGAL's path trees may not be shared), the first solve in `add_agent`, the records of reached targets.

Checked by the main session: the diffs of solver, grid, tactical step and trees; golden scenarios with 0, 4 and 8 workers; 426 new
random simulations against the C++ (185,650 results), recorded until the C++ hung or the time limit of two minutes; all tests.

### Final review and state
**Review** (fable, 31 min, 154 tool calls, 237k tokens). Results: nothing found that depends on workers, forks, history or ids; its own
random scenarios compared C++, Rust, and Rust with random workers and forks for all models. Threads: three real defects that
the main session had overlooked when it read that code. Fixed (opus, 53 min), each with a test that failed before:

- A deadlock: a worker logged that the trace file cannot be written, and the callback waited for the GIL held by the thread that waited for
  the worker. Workers never log now, by construction.
- Simulations with the same `worker_count` waited for each other's work in the shared pool: 155 ms instead of 2. The threads help one
  simulation at a time now, others go on alone (7 ms in the same test).
- `reached_targets()` had duplicates if another thread added agents during an iteration.

Also: `close()` frees models that refer to their simulation; a way to force the parallel path in tests, which fail now in six ways of
breaking it; CI compares 4 workers with the C++ as well; better docs for threads, forks of the process, subclasses.

**Checks of the final state** by the main session: 587 Rust tests (release; the fixing agent also with overflow checks), 1538 Python tests, golden
scenarios identical with 0 and 4 workers, the reviewer's scripts, 214 more rounds of the stress test with threads and forks.

**Final measurement**, 1000 agents, ms per step, medians of 7 alternating runs, M1 with 4 fast cores and some other load:

| Model | C++ | Rust | 2 workers | 4 workers |
|---|---|---|---|---|
| Collision free speed | 1.82 | 1.13 (1.6x) | 0.47 (3.9x) | 0.40 (4.5x) |
| Tordeux 2016 | 1.80 | 1.12 (1.6x) | 0.47 (3.8x) | 0.40 (4.5x) |
| Motivation | 2.06 | 1.33 (1.5x) | 0.55 (3.7x) | 0.45 (4.6x) |
| Anticipation velocity | 1.76 | 1.02 (1.7x) | 0.43 (4.1x) | 0.37 (4.7x) |
| Social force | 1.37 | 0.85 (1.6x) | 0.38 (3.6x) | 0.35 (4.0x) |
| Centrifugal force | 3.49 | 2.11 (1.7x) | 0.84 (4.2x) | 0.64 (5.4x) |
| Warp driver | 23.33 | 10.77 (2.2x) | 4.01 (5.8x) | 2.86 (8.2x) |

Cycles on one thread, less sensitive to other load: 0.46 to 0.65 of the C++.

**What the C++ could take over** without changing results: the solver sweeping only rows that can still change (in `libfloorfield`, which it
shares), keeping the path trees of all steering locations, positions in the neighborhood grid (but in the old order),
computing the warps once per sample or neighbor, looking up the clearance once per agent.

**Open**: the points under "Result"; steered agents on workers; the records of an agent added at its target right after a failed iteration (same in
the C++); CLAUDE.md still says that models implement `OperationalModel`, now it is `Model`.

