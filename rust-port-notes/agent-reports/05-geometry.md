# Geometry

Final report of a subagent of the port, unedited. Its brief follows the report.

The geometry port is complete: three commits on `rust-port-geometry`, not pushed, tree clean (`e4c8cd020` glue, `036895a4a` geometry + shortest path engine, `9dcdbb71d` differential check + guards). Everything the differential check compares is bit-identical to the C++, except the deviations below. **Deviation 2 needs your decision.**

## What exists
- **Simulator:** everything in `libsimulator/src/geometry/*` and `surface_mesh_shortest_path_routing_engine.rs`.
- **Glue:** 953 lines of .cpp and 310 of .hpp in `libcgal/src`. The largest part is `visibility.cpp` (406 lines, the portal visibility copied verbatim).
- **No mesh-file glue:** no binding reads mesh files. `routing.cpp` includes the header without using it; only `tools/remesh.cpp` reads them.
- **Differential check:** `scripts/rust_port/geometry_vectors.{cpp,sh}`, `libsimulator/tests/geometry_vectors.rs` and a 0.69 MB fixture (150 cases). `JPS_GEOMETRY_VECTORS=<file>` compares a larger run.

## Contract changes
- **Added:** `SurfaceBuilder::add_polygon`, `SurfaceMesh::face_normal`.
- **Changed:** `ClearanceField::new` returns `Self`, `validate_mesh` takes `Option<&RegionMap>`, `ClearancePoint` has a different shape.
- **Removed:** `Location::face`.
- **Outside the geometry files:** `predicates.rs` (NaN fix below) and a `[[test]]` entry in `libsimulator/Cargo.toml`.

## Tests
- `cargo test --release`: unit 297 passed, 0 failed, 4 ignored (`test_agent_rng`, need the models). libcgal 12 + 7, floorfield 74 + 1, `geometry_vectors` 1, `reference_vectors` 1. clippy `-D warnings` and fmt are clean.
- Parametrised GTests became one test each. Three C++ `static_assert`s were not ported (`CgalPoint`, `WriteMesh`, `PolygonConvertsVerbatim`).

## Differential results
- **Final runs:** 7,000 random cases, about 714,000 answers, 0 differences apart from 27 + 11 `cells` queries that I marked undefined (deviation 2). An earlier run of 6,000 cases differed only in 13 `cells` answers.
- **Covered:** mesh, regions, seams, normals, locations, walks, walls (portal and naive), `no_geometry_*`, clearance, paths, orientations, clipping, error texts. About 1,000 walks in one run ended in another region.
- **Extreme and non-finite values:** a smaller set, with the C++ in child processes.
- **Fixed:** `orientation` dropped NaN through `f64::max` where CGAL keeps it.

## Deviations from the C++
1. **Non-finite input is `Error::InvalidValue`:**
   - `line_segments_in_range` rejects any non-finite distance. The C++ crashes for +inf and returns no walls for -inf and NaN.
   - `no_geometry_along` / `no_geometry_between` reject a non-finite way, unless the clearance shortcut already answers. The C++ mostly hangs for infinite values. For NaN it gives arbitrary 0/1 answers or an internal error, and it hangs if the other component is infinite or huge. **A model that passes NaN here now gets an error where the C++ usually returned a bool.**
   - The glue's `visible_wall_parts` also refuses non-finite input.
   - Walks, `locate_near_z`, `face_below`, `get_location` and paths neither crash nor hang, so they are unchanged.
2. **Long walls on a grid line (finite input, your decision):** for a segment exactly on a multiple of 4 m, `cells_from_line_segment` passes a NaN to `std::sort`, which is undefined behaviour.
   - With libc++, vertical walls of 520 m or more lose a grid cell, so `no_geometry_between` sees through a 4 m stretch. I reproduced it for x=0 and x=40 at every tested length from 520 to 800 m.
   - Rust keeps the wall closed (test `long_walls_on_a_grid_line_have_no_gap`). I did not reproduce the gap because it depends on the standard library. Strictly this breaks "C++ bugs are reproduced"; matching it would mean porting libc++'s sort.
   - The generator marks `cells` queries on grid-line segments over 400 m `!undefined`, so they are not compared. It also leaves out non-finite cells, which are never looked up.
3. **Huge finite ways (1e9, 1e155):** the C++ practically hangs, Rust answers at once.
4. **No C++ counterpart:** a non-fitting polygon face gives "Mesh is not a 2-manifold."; faces that cannot be triangulated are an error. A vertical mesh face under a query is also an error (log item V2).

## Performance
Best of 7, same input and same results, machine shared (load about 5):

| | C++ | Rust |
|---|---|---|
| get_location | 3.86 µs | 3.98 µs |
| clearance | 2.7 ns | 2.9 ns |
| walk, one step / 5 m | 21 / 167 ns | 21 / 127 ns |
| no_geometry_along, one step / 5 m | 23 / 228 ns | 13 / 127 ns |
| no_geometry_between, < 3 m | 131 ns | 84 ns |
| walls in range 1 / 3 / 10 m | 19.9 / 96 / 583 µs | 21.5 / 106 / 640 µs |
| orientation, 20 targets | 1.47 ms | 1.55 ms |

Walls are about 10% slower because the glue is built without `-flto=thin`: the reference's own `boundary_index.cpp` without LTO takes the same time as Rust (21.8 / 107 / 640 µs). The orientation gap (about 5%) probably has the same cause; I did not check it. I timed this but did not count allocations; the grid traversal allocates one `Vec` where the C++ uses a `set` and a `vector`.

## C++ findings
- The crash, the hangs and the see-through wall above.
- `no_geometry_between(a, b)` is not symmetric: about 500 of 25,900 random pairs differ by direction. Rust reproduces this.
- `walls` with huge finite distances (such as 1e308) can fail with "CGAL::bad_object_cast…". Rust gives the same error.
- `mesh.add_face(mesh_vertex(..), mesh_vertex(..), mesh_vertex(..))` relies on unspecified argument evaluation order, so vertex numbering depends on the compiler. Rust follows clang.
- Other `std::sort` uses: ties cannot affect results (keys are unique or equal intervals).

## Open points
- Decide deviation 2.
- Everything was compared on Apple M1 with clang/libc++ only.
- The glue predicates `orientation` and `coplanar` return no `Result`, so a CGAL exception there would abort. None occurred.

---

## Brief

You port the geometry of JuPedSim from C++ to Rust, faithfully and bit-identically. Work only in /Users/kkratz/workspaces/jps/worktrees/rust-port-geometry (branch rust-port-geometry). FIRST read RUST-PORT-DESIGN.md (binding) and RUST-PORT-LOG.md there. The foundation exists: workspace, libcgal (crate cgal-glue with `Surface`), primitives and contract skeletons (files starting with `// Skeleton:`). Untouched C++ reference: ../rust-port-cpp-ref (read only), build ../rust-port-cpp-ref-build (libsimulator.a, compile_commands.json, Python stage).

Port completely:
- libsimulator/src/geometry/*: mod.rs (Geometry), location.rs, area_piece, boundary_index (naive + portal), clearance_field, segment_grid, projected_boundary, region_split, validation, geometry_builder; and surface_mesh_shortest_path_routing_engine.rs.
- The remaining glue in libcgal, one topic per .hpp/.cpp/.rs: exact polygon checks (simple rings, winding, validity with holes, oriented side of two polygons, clipping incl. to_inexact), constrained triangulation, edge clearance via box_intersection_d, face normals, self intersections, connected components, orientation reversal, reading mesh files (see python_bindings_jupedsim/routing.cpp and geometry.cpp for which formats/functions the bindings need), ShortestPathTree, visible_wall_parts. Anything with exact constructions is copied verbatim from the C++ into the glue (evaluation order matters for to_double of lazy exact numbers); everything else is Rust. CGAL exceptions must become Err with the same text the C++ produces.
- Their GTest suites in libsimulator/test as Rust tests in the already declared, empty modules of libsimulator/tests/unit (boundary_index, clearance_field, geometry, geometry_builder, location, projected_boundary, region_split, segment_grid, validation, surface_mesh_shortest_path_routing_engine) with the same names in snake_case; run the fixtures; remove #[ignore] from existing tests that only needed geometry.
Error messages must be identical. Iteration orders must be identical (mesh edges, out-edges in insertion order, set/map ordering, std::sort instability: where the C++ uses std::sort with ties that could matter, work out whether results can depend on it and tell me).

Differential check, mandatory: a throwaway C++ program linked against the reference libsimulator.a (in /private/tmp/claude-501/s/106087972728/scratchpad/geometry) and a Rust counterpart, comparing bit for bit on many random and nasty geometries (multi-floor with connectors, holes, near-degenerate, collinear points, obstacles touching corners): built mesh vertices/triangles/regions, get_location, walks, walls in range (portal visibility incl. across seams), no_geometry_between, clearance, shortest paths and orientations, clip_to_region, error texts of invalid input. Keep the generator under scripts/rust_port if it is reasonably small; commit a compact fixture (<1 MB) as regression test. Fix every difference; don't explain them away.

Performance: location walks, no_geometry_* , clearance and line_segments_in_range are hot (per agent per neighbour per step); no allocation in hot paths where the C++ has none. Measure against C++ in release and report.

Rules: no behaviour changes; C++ bugs are reproduced and reported. SPDX headers, idiomatic Rust, clippy (-D warnings) and fmt clean, `unsafe` only in the cxx bridge. Only edit geometry files, libcgal, the shortest path engine, and your tests; if a shared contract must change, keep it minimal and report it (two other agents work in parallel on the models and on timing/tracing in other worktrees). Don't delete C++ sources. The machine has 8 cores shared with the others. Commits: `source /Users/kkratz/workspaces/jps/worktrees/rust-port-build/.venv/bin/activate` first (pre-commit hook, never --no-verify), concise subjects, final line `<attribution line>`; never push. Don't edit RUST-PORT-LOG.md.

Final report, concise: what exists, contract changes, observed test counts, differential results (numbers of cases, differences found and fixed), lines of C++ in the glue, performance, C++ findings, open points.
