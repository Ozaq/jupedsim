# Foundation

Final report of a subagent of the port, unedited. Its brief follows the report.

The foundation is finished and committed on branch `rust-port`. Five commits, all through the hook and signed, not pushed:
- `87f24a6ec` workspace, floorfield as plain Rust
- `957fe11ab` cgal-glue
- `c9121ce4c` primitives
- `3d90df384` contracts
- `b94de6d5d` tests

The working tree is clean. The geometry, agents+models and timing/tracing agents can start.

## What exists (/Users/kkratz/workspaces/jps/worktrees/rust-port)

**Complete**
- The Cargo workspace.
- `libcgal` (crate `cgal-glue`, with the full `Surface` handle).
- `libfloorfield` without cxx.
- In `libsimulator/src`:
  - the primitives, the logger and `agent_rng`
  - all model state structs, `OperationalModelState` and `CustomModelState`
  - `generic_agent`, `agent_generations`, `neighborhood_search`, `environment_query`, `agent_view`
  - records, destination, `routing_target`, stages and `StageManager`
  - the three decision systems and `agent_removal_system`

**Skeletons: real signatures, `todo!()` bodies**
- `geometry/*`; most of `location.rs` is done, but `walk_on_surface` is missing.
- The 7 model files. Constructors and seeding are done, except `WarpDriverModel::new`. The private C++ helpers are not declared; see the C++ headers.
- Both routing engines, `route.rs`, `simulation.rs`, `timing.rs`, `tracing.rs`.

Each skeleton starts with `// Skeleton: remove with the last todo!().` and an `allow`. Delete both when the file is done. All modules are declared in `lib.rs`.

## Checks (observed on the final commit)
- `cargo clippy --workspace --all-targets -- -D warnings` is clean. `cargo fmt --check` was clean before a last two-line edit, after which I ran `cargo fmt`.
- `cargo test --workspace`: 186 passed, 0 failed, **35 ignored**.

| Suite | Passed | Ignored |
|---|---|---|
| simulator unit | 103 | 35 |
| reference vectors | 1 | 0 |
| simulator doctest | 1 | 0 |
| floorfield | 74 | 0 |
| cgal-glue | 7 | 0 |

- Of the ignored tests, 31 need the geometry and 4 need geometry and models.
- I ran the ignored tests in a scratch copy with a throwaway flat geometry: 28 of 35 passed. The other 7 stopped at a `todo!()`: 3 need several floors, 4 need model bodies. **Those 7 have never run to the end.**

## Differential results against the C++ reference build
- **Primitives:** the committed fixture matches. A run with 20,000 rounds (364 MB of vectors) showed no difference in dev or release. It first exposed a tie-rounding difference between Rust and {fmt}, now fixed in `FmtDouble`. To repeat: `scripts/rust_port/reference_vectors.sh`.
- **Neighborhood search:** 6,000 random queries (19,752 neighbors) return the same agents in the same order.
- **Texts:** agents with all 8 states, model names, constraint errors, records, and stage/transition errors are byte-identical. These two were one-off checks and are not in the repository.

## Where contracts differ from the design or the C++
- Geometry queries that can throw deep down return `Result`: `no_geometry_*`, `walls_*`, and the filter of `other_agents_in_range_if`.
- Renamed overloads:
  - `no_geometry_between(Vector)` is `no_geometry_along`
  - `reroute`, `reroute_to_stage`, `reroute_to_location`
  - `add_agent`, `add_steered_agent`
- `NeighborhoodSearch` stores indices and must be given the same slice on every query. `remove_agent` is dropped; nothing uses it.
- `agents_in_range` returns an iterator instead of taking a filter.
- `Stage` is one struct with a `StageKind`. The stateless decision systems are free functions. Transitions hold `StageId`s and get the `StageManager` passed in.
- `GeometryBuilder` takes `PolyWithHoles`, `SegmentGrid::Cell` is integer, and unvalidated meshes are a `PolygonMesh`.
- **Behaviour deviation for the log:** `Simulation::agent_mut` fails while a model runs. The C++ allows it during callbacks.
- Predicates use CGAL's static filter, then the `robust` crate, and CGAL itself for magnitudes outside [1e-70, 1e90).
- `clippy::module_inception` is allowed in `operational_models`, because the file names follow the C++.

## C++ findings
- `LineSegment::lot_point` is declared but never defined.
- `face_below`/`faces_at` dereference null on a vertical face (undefined behaviour in release). The Rust returns an error.
- The `Timer` docs say push/pop also records a trace. Only the scoped macro does.
- An exception thrown in a Python logging callback propagates through the simulation. Rust callbacks return `()`, so this cannot happen there.
- `NeighborhoodSearch::remove_agent` is unused. `normalise_and_validate_mesh` and `NaiveBoundaryIndex` appear to be used only by tests.
- After a failed step, `_previous` holds the half-computed generation. This is reproduced and not observable.

## Open for the next agents
- **Tests:** `libsimulator/tests/unit/main.rs` already declares a module for every C++ suite, so nobody needs to edit it.
  - 16 suites are still to port: boundary_index, clearance_field, floorfield, geometry, geometry_builder, location, projected_boundary, region_split, route, routing_engine, routing_target, segment_grid, simulation, stage, surface_mesh_shortest_path_routing_engine, validation.
  - All but `test_simulation.rs` are empty; that one holds only a check that `Simulation` is `Send`.
  - `geometry_fixtures.rs` and `mesh_fixtures.rs` are ported, but they need `GeometryBuilder` and `normalise_and_validate_mesh`; most have not been run.
- Remove `#[ignore]` as the geometry and then the models land.
- `routing_target`, stages, `StageManager` and the tactical, strategical and removal systems are implemented but have **no behavioural tests yet**. Whoever ports their suites should check them.
- `Destination::new` carries `#[expect(dead_code)]`. Remove it when `FloorfieldRoutingEngine::register_destination` uses it, otherwise clippy complains.
- **Python bindings:** `AgentView<'a>` borrows, so PyO3 cannot store it for a callback without `unsafe` or rebuilding it from the simulation. `Simulation` uses `RefCell` and is not `Sync`, so its class needs `unsendable` or similar.
- Not ported because they test C++ mechanics only:
  - the Kernel static asserts and `CgalAccessorsExposeStorage`
  - the move part of `UniqueId.CanBeMovedAndCopied`
  - `DoesNotSwallowArbitraryTypesImplicitly`
  - the `to_string`/address fallbacks of `format_any`
- The CMake build of this branch no longer works, as expected.

---

## Brief

You build the foundation of a faithful Rust port of JuPedSim (a C++ pedestrian simulator). Work in /Users/kkratz/workspaces/jps/worktrees/rust-port (git branch rust-port). FIRST read RUST-PORT-DESIGN.md there: it is binding. CLAUDE.md there describes the repo. The C++ being ported is in libsimulator/src; the untouched reference checkout is ../rust-port-cpp-ref (read only), its build ../rust-port-cpp-ref-build (compile_commands.json shows exact flags/defines; it may still be running tests, don't write into it).

Three other agents will build on your work in parallel (geometry; agents+models; timing/tracing/logging), so the deliverable is a compiling, tested workspace with stable shared contracts.

Deliver:
1. Root Cargo workspace (edition 2024, committed Cargo.lock, release profile sensible for performance e.g. lto="thin"/codegen-units, workspace lints modest), crates `cgal-glue` (libcgal/), `simulator` (libsimulator/, Rust files next to the C++ ones), existing `floorfield`. The existing libfloorfield uses cxx bridge + staticlib and the CMake build; make the floorfield crate a plain rlib Rust API (drop the cxx bridge, keep semantics, keep its 74 tests passing; exported functions return Result with the same message texts). The CMake build of this worktree may break: that is fine, the reference build exists. Put `target/` in .gitignore.
2. `cgal-glue` build proof: build.rs with cxx-build compiling against third-party/cgal (all package include dirs; check how find_package(CGAL) sets them) and third-party/boost-1.91.0, with the flags/defines listed in the design and in compile_commands.json. Implement the opaque `Surface` handle fully: construct from vertices + triangles (incl. incremental add_face that reports a rejected face the way GeometryBuilder::build needs it), halfedge table export (indices and circulation order identical to CGAL: halfedges_around_face(mesh.halfedge(f)), faces_around_target(mesh.halfedge(v)), edges() order and halfedge(e,0/1), border flags), AABB tree queries used by geometry.cpp (first hit below, all faces on vertical line). The remaining glue is done by the geometry agent; structure the bridge so files can be added per topic (one bridge module + one .hpp/.cpp per topic).
   C++ exceptions must arrive as Err with what().
3. `simulator` modules, fully ported with their GTest tests as Rust tests: error.rs (simulation_error), fmt (FmtDouble exactly like {fmt}, plus helpers for `{}` of floats in messages), unique_id.rs, kernel.rs, predicates.rs (orientation, do_intersect following CGAL's case analysis incl. degenerate segments, coplanar, collinear), line_segment.rs, aabb.rs, ellipse.rs, mathematics.rs, polygon.rs (including PolyWithHoles struct and as_wkt), geometric_functions.rs, id_and_name, simulation_clock.rs, surface_mesh.rs (the Rust halfedge tables + helper iterators), agent_rng.rs (splitmix64, xoshiro128++ and, if models use them, the boost distributions: grep the models).
   Every inexact construction must copy CGAL's formula and operation order: read the vendored headers (e.g. squared distance point/line uses the supporting line coefficients with special cases for axis-parallel lines; check the Epick static-filter variants too).
4. Contract skeletons that compile, with real signatures and doc comments ported, bodies `todo!()` where they belong to others: geometry/ (mod.rs Geometry, location.rs Location, boundary_index.rs, clearance_field.rs, segment_grid.rs, region_split.rs, projected_boundary.rs, validation.rs, geometry_builder.rs, area_piece.rs), generic_agent.rs, agent_generations.rs, neighborhood_search.rs, environment_query.rs, agent_view.rs, operational_models/{mod,operational_model,operational_model_state,operational_model_type,<each model>,<each model>_state,custom_model}.rs, records.rs, destination.rs, routing_target.rs, routing_engine.rs, floorfield_routing_engine.rs, surface_mesh_shortest_path_routing_engine.rs, stage*.rs, route.rs, the three decision systems, agent_removal_system.rs, simulation.rs, logger.rs, timing.rs, tracing.rs. Declare all modules in lib.rs so that others only edit their own files. State structs of the models can be ported fully (they are small).
   Implement fully (they are small and everyone needs them): generic_agent, agent_generations, neighborhood_search, environment_query, agent_view, operational_model*, custom_model state, logger (process-wide callbacks as in C++).
5. Differential check of the primitives: a small throwaway C++ program linked against the reference (compile it into the scratchpad /private/tmp/claude-501/s/106087972728/scratchpad/foundation) that writes hex-float test vectors for kernel/line_segment/aabb/ellipse/mathematics/polygon/do_intersect/rng incl. degenerate and extreme inputs, plus {fmt} doubles; a Rust test/example compares bit for bit. Commit a compact version of the vectors as a test fixture (libsimulator/tests/data/, < 1 MB) so it stays a regression test, plus the generator source under scripts/rust_port/.

Rules: no behaviour changes; C++ bugs are reproduced and reported to me. SPDX header in every source file. Keep the doc comments' content, idiomatic Rust (no C++-isms such as getters for everything where a pub field does), cargo clippy clean, cargo fmt. The machine has 8 cores and other work running. Avoid `unsafe` outside the cxx bridge. Don't delete the C++ sources. Commit in sensible steps with concise subjects (optional bullets), each message ending with the line `<attribution line>`; commits are SSH-signed automatically; do not push. Stage only files you made: another agent works in scripts/rust_port/golden* in the same tree. Do not edit RUST-PORT-LOG.md; instead report to me.

Final report (concise): what exists, any contract deviating from the design and why, test counts actually observed, differential results, C++ findings, things left open for the next agents.
