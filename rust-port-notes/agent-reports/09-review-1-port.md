# Review 1 port

Final report of a subagent of the port, unedited. Its brief follows the report.

# Review of the Rust port (HEAD 0f3c25944), compared with the C++ reference 471f1ef12

**Verdict**
- **Where it is wrong:** I found no wrong simulation result and no unsound `unsafe`. Two inputs from Python still kill the interpreter. One of them (F1) is a regression against the C++.
- **Before merging:** the vector tests are tied to the macOS maths library (F2), and the Linux CI test job is broken (F3).
- **Maintainable by a small team:** yes for models and simulation logic. Only conditionally for the binding and CGAL layers, see the assessment.

RAN = I executed it, READ = from the code only. Rust root: `/Users/kkratz/workspaces/jps/worktrees/rust-port`. Paths below are relative to it. Nothing outside my scratch directory was changed.

## Findings by severity

**F1. A large region can abort the Python process; C++ raises `MemoryError`. (RAN, regression, not in the log)**
- Where: `libsimulator/src/geometry/clearance_field.rs:109`, `vec![max_clearance; (width * height) as usize]`. It is built for every region in `libsimulator/src/geometry/mod.rs:130`.
- Cells are 0.5 m and nothing limits their number. Legal coordinates reach +-100 km, which by arithmetic is up to about 640 GB.
- How it shows: 40 km x 40 km region with address space capped at 2 GB above current use. C++ raises `MemoryError: std::bad_alloc` and Python goes on. Rust prints "memory allocation of 25600640004 bytes failed" and dies with SIGABRT. `catch_unwind` cannot catch this.
- It needs an extreme geometry or a memory limit (cluster job, container).
- Fix: a cell limit with a normal error, as the floor field has (`libfloorfield/src/multi_region.rs:206`), or `try_reserve_exact`.
- READ only: `WarpDriverModel` `num_samples` has no upper limit either (`libsimulator/src/operational_models/warp_driver/warp_driver_model.rs:755`).

**F2. The recorded test vectors only hold for the maths library they were recorded with. (Evidence RAN; `cargo test` itself not run on Linux)**
- Where: `libsimulator/tests/{model,simulation,geometry,reference}_vectors.rs` compare bit patterns recorded on macOS, with no tolerance or platform gate.
- Linux libm differs. For the same 100,000 inputs, Debian trixie arm64 against this Mac: `exp` differs in 180 results, `cos` in 4065, `atan2` in 95.
- The tests notice such differences. In a private copy I replaced `exp` in the models by a variant differing from macOS in 159 of 100,000 results, by at most one last bit. `model_vectors` and `simulation_vectors` then failed; `reference_vectors` and the 401 unit tests passed.
- So expect `cargo test --release --workspace`, which README and CONTRIBUTING tell everyone to run, to fail on Linux, probably on Windows, and possibly after a macOS update.
- The C++ tests had no such files. Re-recording needs the old C++ build (`scripts/rust_port/README.md`), so the team cannot refresh the files once that is gone, or after a deliberate model change.
- Fix: decide now. Either gate the bit comparison to the recording platform and use a tolerance elsewhere, or let the Rust build write the files and treat them as regression data.

**F3. The Linux CI test job fails and tests neither Rust nor the library. (RAN the CMake part)**
- Where: `scripts/ci/gh_build_linux.sh`. It passes `-DWERROR` and `-DBUILD_TOOLS`, which CMake reports as unused, then builds target `tests`: "No rule to make target `tests'".
- Workflows are a declared non-goal of the design, but this blocks a merge. With "Linux, Windows, Python 3.12/3.13 not tested at all" in the log, nothing covers those platforms.
- Fix: run `cargo fmt`, `clippy`, `cargo test`, `maturin develop` and `pytest` on Linux, macOS and Windows.
- Also READ in `.github/workflows/cibuildwheel.yml`: line 117 sets `CMAKE_BUILD_PARALLEL_LEVEL`, which now has no effect. The wheel is abi3 for 3.12+, so separate 3.12/3.13/3.14 wheel builds are redundant.

**F4. A target area with a huge finite coordinate segfaults. (RAN, same in C++, not in the log)**
- Example: `jps.Exit([([(1e308,0),(1,0),(1,1)], region)])`, then `add_target`: exit 139, in `CGAL::Arr_segment_traits_2::Intersect_2`, called from `clip()` in `libcgal/src/polygon.cpp:97`. 1e300 still works.
- `libsimulator/src/polygon.rs:53` checks only for finite values, while region coordinates are limited to 100 km (`libsimulator/src/geometry/geometry_builder.rs:116`).
- It also means `cgal_glue::polygon::clip`, a safe Rust function, can crash on safe input.
- Fix: apply the 100 km limit in `Polygon::new`.

**F5. `Sync` for `Surface` depends on a macro nobody checks. (RAN a compile probe)**
- Where: `libcgal/src/surface.rs`, `unsafe impl Sync for ffi::Surface`. It is justified by CGAL's mutex around the lazily built search tree, which exists only with `CGAL_HAS_THREADS`.
- The macro is defined in this build, so the code is sound here. It comes from Boost's platform detection; `libcgal/build.rs` neither sets nor checks it. If it were missing, this would be a silent data race.
- Fix: `#ifndef CGAL_HAS_THREADS` / `#error` in `libcgal/src/surface.hpp`.

**F6. Some tests cover a copy of the step logic. (READ)**
- `OperationalDecisionSystem::run` (`libsimulator/src/operational_decision_system.rs:37`) and `AgentGenerations::step` (`libsimulator/src/agent_generations.rs:62`) are called only by tests. Production uses `Simulation::move_agents` (`libsimulator/src/simulation.rs:527`), which repeats the sequence.
- The real path is covered by `test_reentrancy.rs` and the simulation vectors, but the copies can drift apart unnoticed.
- Fix: remove the two functions and test through `Simulation`.

**F7. Unused public code, hidden because `pub` silences the compiler. (RAN a search script)**
- No caller at all: `Location::can_walk_straight_to` (`libsimulator/src/geometry/location.rs:129`).
- Only tests call: `mathematics::{almost_equal, sigmoid, c_cbrt}`, `projected_boundary::region_boundary`, `validation::check_min_clearance`, `Error::is_simulation_error`, `Simulation::agent_mut`, `WarpDriverParameters::with_sigma`, `Polygon::into_ring`.
- Much of it was already unused in the C++. Fix: delete it, or make it `pub(crate)`.

**F8. Inherited behaviour worth a decision. (RAN, identical in both builds)**
- `dt` is not validated: a negative `dt` walks agents backwards; NaN/inf fails only later with "coordinates must be finite".
- If a step fails, agents already marked for removal are gone but missing from `removed_agents()`.
- A cycle simulation -> Python model -> simulation is never garbage collected. PyO3's `__traverse__`/`__clear__` could fix it.
- A built-in model object is used up even when the `Simulation` constructor fails.

**F9. Leftovers (READ)**
- "C++ core": `jupedsim.org/docs/index.rst:25`, `docs/cookbook/basics.rst:42`, `docs/cookbook/basics/log_messages.py:4`, `docs/debugging/profiling_and_timing.rst:8` and further places there, `jupedsim.org/www/notes/2026-10-09-coding-style.md:11`, `python_bindings_jupedsim/trace.rs:10`, `python_modules/jupedsim/jupedsim/pyjupedsim.pyi:2081`.
- `RUST-PORT-DESIGN.md:99` and log D3 say `RefCell`; the code uses `AtomicRefCell` and `Mutex`. The design calls `NeighborView::state` a `Cow`; it is an enum.
- `clearance_field.rs:21` names `walls_nearby`, which does not exist.
- The source folder `python_bindings_jupedsim/temporary/` still has that name.

## Maintainability

**For**
- Model and simulation code reads almost line by line like the C++. A physicist can follow and change a force term.
- No `unwrap`, `expect` or `panic!` in non-test core, glue or binding code. The bindings forbid `unsafe`, and the glue has four justified `unsafe impl`s plus the bridges.
- Failed operations leave a usable simulation. Several C++ crashes and hangs are now clean errors.
- Strong tests, no clippy warnings, one build command.

**Against**
- Still two languages: the hardest geometry stays in C++/CGAL (`libcgal/src/visibility.cpp`, 407 lines), now behind a `cxx` bridge.
- The binding layer is the hard part: two-phase construction through `Late`, three macros for states, `class.rs` rewriting attributes into `property`, and 397 lines in `conversion.rs` that imitate pybind11's argument rules. This buys compatibility. If the team can accept small API differences, much of it could go.
- `libsimulator/src/tracing.rs` (1099 lines, about half tests) is an own Perfetto writer that the team now owns.
- Type stubs were generated and are now written by hand. `stubtest` catches mismatches.
- Small duplication: `CellHasher` and `IntegerHasher` are the same hash; `as_point` exists in both `surface.cpp` and `shortest_path.cpp`.

**Adding an operational model (READ)**
- Core: a folder with model and state, then entries in `operational_models/mod.rs`, `operational_model_type.rs` and `operational_model_state.rs`.
- Bindings: one new file, plus `lib.rs` and `operational_model_state.rs`.
- Python: `__init__.py`, `simulation.py`, `pyjupedsim.pyi`.
- That is about the same number of places as in the C++, plus the stub. A short checklist in CONTRIBUTING would help. Python models avoid all of this.

**My judgement:** maintainable if at least one person learns Rust ownership and PyO3 properly. Without that person, the bindings are the risk, not the physics.

## Checked and found sound

RAN on macOS arm64, Python 3.14:
- `cargo clippy --all-targets`: no warnings. `cargo test --workspace --release`: all pass. `pytest python_modules/jupedsim/tests`: 1420 passed, 70 slow ones not run.
- Python models that raise, return wrong values or NaN, or call back into the simulation: same errors, ids and state in both builds.
- Delegated models, state mappers, filters, stored views, views used from other threads: identical.
- Closed simulations, odd id types, number conversions, foreign geometries, degenerate polygons: identical apart from the logged V10/V11 differences.
- Extreme parameters up to 1e300 and all `dt` edge cases: identical, or Rust answers where C++ hangs or crashes. This confirms V8; log C5 still says "to be checked".
- Attributes, copy, pickle, equality, repr and subclassing of all native classes: equal apart from the base class and clearer messages.
- Log callbacks that raise or replace themselves: no deadlock.

READ:
- The AABB tree is built in the constructor, and `ShortestPathTree` keeps its `Surface` alive.
- Every bridge function returns `Result` except `new_surface_builder`, `orientation` and `coplanar`. An exception there would terminate the process; I found no input that causes one.
- Routing, stages, neighborhood search, social force, warp driver and random numbers match the C++.

## Not covered
- Linux and Windows builds, Python 3.12/3.13, free-threaded Python, slow tests, notebooks, speed claims.
- Not read: most of `geometry_builder.rs`, `validation.rs`, `region_split.rs` and `projected_boundary.rs`; the collision-free speed, Tordeux, motivation and anticipation models; part of the centrifugal force model; the `libfloorfield` changes; most test code.
- A simulation nested inside a model callback: my script was faulty, so there is no result.

Scripts are in `/private/tmp/claude-501/s/106087972728/scratchpad/review/exp`; `both.sh <script>` runs one with both builds.

---

## Brief

Review a port of the pedestrian simulator JuPedSim from C++ to Rust. You did not write it and nobody has reviewed it as a whole. The owner wants to know two things: is this Rust code something their small research team could maintain, and where is it wrong. Be critical; a review that only confirms is worthless, and so is one padded with nits.

Where:
- Rust port: /Users/kkratz/workspaces/jps/worktrees/rust-port (branch rust-port). Crates: libcgal (C++ glue over CGAL + cxx), libfloorfield (existed before the port as Rust, apart from small changes), libsimulator (the core), python_bindings_jupedsim (PyO3). Same file structure as the C++.
- C++ original: /Users/kkratz/workspaces/jps/worktrees/rust-port-cpp-ref, built in ../rust-port-cpp-ref-build (Python: `PYTHONPATH=../rust-port-cpp-ref-build/stage ../rust-port-cpp-ref-build/.venv/bin/python`).
- RUST-PORT-DESIGN.md is the binding design, RUST-PORT-LOG.md the log with known deviations (V*) and known C++ bugs (C*). Do not report those again unless a claim there is false; do check some of them.
- Bit-for-bit comparisons on recorded and random inputs pass, so plain numerical porting mistakes on common paths are unlikely. Spend your time where those comparisons cannot see.

Read-only: do not edit, build in or commit to the rust-port worktree, the reference, its build, or any other worktree; another process uses rust-port-ci. If you want to build or experiment, copy what you need to /private/tmp/claude-501/s/106087972728/scratchpad/review (clone the tree with `cp -Rc`, use your own CARGO_TARGET_DIR and venv). Nothing is pushed or posted anywhere.

Look at, in this order:
1. Soundness: every `unsafe`, the cxx bridges and the `Send`/`Sync` impls in libcgal. Verify the justifications against the CGAL sources in third-party/cgal (e.g. the claim that the AABB tree is built in the constructor and the lazily built search tree is guarded by a mutex, also in the configuration compiled here: look for CGAL_HAS_THREADS and what the build defines). C++ exceptions across the bridge: functions that return no `Result`. References into C++ objects and their lifetimes.
2. Rare paths the comparisons miss: error handling, what state a failed operation leaves behind (add_agent, add_stage, iterate failing halfway, errors raised by Python models or log callbacks at various points), integer conversions and overflow (`as` casts; release profile without overflow checks vs. wrap in C++), panics reachable from Python (unwrap, expect, indexing, RefCell-like borrows, PyO3 PanicException), id counters, closed simulations, unusual but legal parameters, empty geometries.
3. Differences in behaviour between the C++ and the Rust that the log does not list. Compare at least simulation, routing/floor field routing, stages, neighborhood search, agent view, two operational models and the bindings side by side with the original.
4. Python bindings: lifetime of step views, GIL and threads, reference cycles, docstrings and stubs true to the behaviour, API differences.
5. Maintainability: is it idiomatic, readable Rust for people who know C++ better; needless complexity, duplicated logic, dead code, misleading names or comments, tests that test nothing, dependencies that are not worth it, files or functions too large. Is the CGAL glue minimal and consistent? Would a physicist be able to add a new operational model, and what would they have to touch?
6. Leftovers of the C++ version in docs, packaging, comments.

Verify every finding before reporting: reproduce behavioural ones with a small script against both builds, or give the exact code path. Drop what you could not confirm, or mark it clearly as unconfirmed.

Report (concise, plain English): findings ranked by severity, each with file:line, what is wrong, how it shows, whether the C++ has the same problem, and the suggested fix. Then a short, honest assessment of maintainability with the strongest arguments for and against, what you did check and found sound (one line each), and what you did not get to. Distinguish what you ran from what you read.
