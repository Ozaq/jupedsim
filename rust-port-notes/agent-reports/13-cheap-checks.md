# Cheap checks

Final report of a subagent of the port, unedited. Its brief follows the report.

All six goals are done in `/Users/kkratz/workspaces/jps/worktrees/rust-tooling` (branch `rust-tooling`). Six commits, none pushed, hooks active, each ending with the [model] co-author line. The tree is clean.

Final checks, all run on the final content:
- `cargo fmt --all -- --check`: ok.
- `cargo clippy --workspace --all-targets -- -D warnings`: clean.
- `cargo test --release --workspace`: 556 passed, 0 failed, 2 ignored. Before it was 538, so 18 are new (15 properties and 3 `interior_point`). Time 2:00 including the build.
- `cargo test --profile checked --workspace`: the same 556 passed and 2 ignored. The cold run took 2:21, the warm one 1:02.
- `cargo deny check` (0.22.3): advisories, bans, licenses and sources ok. It is installed under the scratch dir only.
- The workflow YAML parses; jobs are rust, deny, wheel, python, sdist, vectors, parity.

**Commits** (oldest first)
1. Forbid unsafe code in `libsimulator` and `libfloorfield`.
2. `[profile.checked]` (inherits release, with overflow checks and debug assertions) and a CI step "Tests with checks" in the `rust` job. It inherits fat LTO; I did not measure whether `lto = "off"` would be cheaper.
3. `deny.toml` and a CI job `deny`. `advisories` is a separate matrix entry with `continue-on-error`. `bans licenses sources` must pass.
4. proptest 1.12 (dev-dependency, `default-features = false`, features `["std"]`) and the property tests.
5. Clippy lints (below).
6. A short `CONTRIBUTING.md` section.

**Properties** (new files in `libsimulator/tests/properties/`; `[[test]] properties` in `libsimulator/Cargo.toml`)
- Fixed seed and few cases by default. `PROPTEST_CASES` and `PROPTEST_RNG_SEED` search wider. A `within(seconds, ..)` helper turns a hang into a failure.
- Neighbourhood grid against brute force, including order. Radii cover negative, huge, inf and NaN. `add_last` is checked against `update`, and `try_for_each` against stopping at the first failure.
- Segment grid against exact i128 arithmetic, with walls on multiples of 4 m and long walls. It checks `intersects_any`, the cells of a segment, exact and approximate distance queries, and far or odd queries (1e300, inf, NaN).
- `FmtDouble`: reads back to the same bits, and gives the shortest digits with the right scientific cutoff.
- Polygon: orientation, `is_simple`, `is_convex` and containment against exact brute force.
- Geometry builder: random operation sequences always give a geometry or an error, never a panic or hang, and a failed build repeats its message.
- Simulation: random operation sequences keep the invariants and give the same bits when played twice. The invariants are ids ascending, counts, region, in-room and not in the pillar, names unique and freed on removal, removals, and agents-in-range and agents-in-polygon against brute force. The default is 100 cases.
- `libfloorfield/tests/interior_point.rs`: a triangle, a monotone polygon, and a polygon with holes each get a point inside.

**Run time:** the `properties` binary takes 1.2 s in release and `interior_point` 0.17 s. 20,000 cases of every property passed without a failure in a dev-profile run of about 5 minutes. 300,000 `interior_point` cases passed in 16 s. Release timing of those wide runs was not measured, and the simulation property was widened to 100 cases afterwards and only re-run at the default.

**Each property shown to fail.** I broke the code temporarily, ran the test and restored the file with `git checkout`; no breakage was committed.
- Neighbourhood: `ceil` to `floor`, caught by `finds_what_brute_force_finds_in_the_same_order`. `add_last` inserting at the front is caught by `adding_one_by_one_is_the_same_as_building_at_once`. Ignoring the visitor error is caught by `stops_at_the_first_failure`.
- Segment grid:
  - A truncated cell of a point and a missing crossing for axis-aligned walls are caught by the cell property.
  - A zero reach window is caught by `intersects_any_agrees_with_testing_every_wall`.
  - A distance filter 10% too wide is caught by `distance_queries_agree_with_exact_distances`.
  - An approximate radius of 3 m is caught by `approximate_distance_query_misses_no_near_wall`.
  - Removing the window bound makes the far-query test allocate until the process is killed by SIGKILL. I did not repeat it, as it hurts a shared machine.
  - Dropping the `along.x != 0.0` guard is not caught. It is an equivalent mutation, because the later `window.inside` drops the NaN points.
- `FmtDouble`: cutoff 16 to 17, caught by `is_the_shortest_and_scientific_outside_the_middle`. A dropped last digit is caught by both properties.
- Polygon: no orientation reversal, boundary counted as outside, and `is_simple` always true are each caught by their property.
- Builder: indexing instead of `get` gives "index out of bounds" and is caught.
- `interior_point`: dropping the vertex avoidance in the scan line is caught by `a_polygon_gets_a_point_inside`. Using the crossing start instead of the middle is caught by all three properties.
- Simulation: the clock advancing twice, removal skipped, a removed agent keeping its name, agents-in-range ignoring walls, and a model nondeterminism injection are all caught.
- Weak spot: removing the neighbourhood-grid rebuild at the end of `iterate` is not caught. It is nearly an equivalent mutation, since the next `iterate` rebuilds first and queries tolerate one step of drift. Only the vector tests would see it.

**Bugs found.** None fixed, as asked.
1. `SegmentGrid::intersects_any` has a false negative when a wall passes exactly through grid corners (rounding of the grid-line crossings drops the cell touched only at one corner). Reproduction: `SegmentGrid::new(vec![wall (-9.5, 9.5)-(14, -14)]).intersects_any((4, -4)-(5, -3))` returns false, although the query touches the wall at (4, -4).
   - The test `a_query_at_a_corner_of_the_grid_that_lies_on_a_wall_intersects_it` is committed as `#[ignore = "..."]`.
   - The algorithm is probably inherited from the C++ and I did not check it against the C++. It is a different failure from C10.
   - The cell property therefore only demands cells touched along a stretch. Rounding may add a cell at an exact corner crossing, which is harmless.
2. `GeometryBuilder::build` accepts coordinates up to 1e5 m, and the clearance raster (0.5 m cells) scales with the bounding-box area. A triangle (0,0), (-1e5,-1e5), (10,0) needs over 30 s and 5 GB. A 100 km square took 30 s and 5.2 GB, and a 10 km square 0.24 s and 1.6 GB. Once the test process was SIGKILLed. The test `a_region_of_the_largest_size_builds_in_seconds` is `#[ignore]`d. The generator avoids +-1e5. It is not a panic, but it is effectively a hang or OOM.
- Nothing found in the neighbourhood grid, `FmtDouble`, polygon, `interior_point`, builder panics, or the simulation invariants and determinism.

**Licences** (`deny.toml`): the allowed list is exactly Apache-2.0, Apache-2.0 WITH LLVM-exception, BSD-2-Clause, LGPL-3.0-or-later, MIT, Unicode-3.0 and Zlib. The crates also use Unlicense (byteorder, termcolor, winapi-util), but each is dual-licensed with MIT, so it passes. Other settings:
- Bans: `multiple-versions` warn, wildcards denied (path wildcards allowed).
- Sources: only crates.io.
- Advisories: yanked denied.
- Proof it can fail: with MIT removed from the allow list, `cargo deny check licenses` prints "licenses FAILED".
- `cargo-deny` populated `~/.cargo/advisory-dbs`, which is a cache outside the repo and the scratch dir. It can be deleted.

**Clippy**
- Adopted, with no hits in library code: `unwrap_used` (lib-level attribute in all four crates, because the helpers of integration tests produced about 230 hits at workspace level), `expect_used` and `panic` (`libsimulator` only), `todo`, `unimplemented`, `dbg_macro`, `exit`, `print_stdout`, `print_stderr`, `string_slice`, `get_unwrap` and `mem_forget`.
- `cast_lossless`: adopted after 13 casts were replaced by `From` (11 in `libfloorfield`, 2 in `test_simulation.rs`).
- `clippy.toml` allows unwrap, expect, panic, print and dbg in tests.
- Not adopted, with production hit counts:
  - `arithmetic_side_effects` 271
  - `indexing_slicing` 247
  - `missing_errors_doc` 219
  - `must_use_candidate` 163
  - `as_conversions` 145
  - `doc_markdown` 140
  - `missing_const_for_fn` 96
  - `needless_pass_by_value` 54
  - `cast_possible_truncation` 51
  - `cast_sign_loss` 20
  - `shadow_unrelated` 20
  - `cast_precision_loss` 17
  - `clone_on_ref_ptr` 12
  - `cast_possible_wrap` 11
  - `expect_used` 11 workspace-wide (8 in `libfloorfield`, 3 in `libcgal` `build.rs`; `libsimulator` has 0, so it is on there only)
  - `missing_assert_message` 10
  - `integer_division` 10
  - `float_cmp` 6, which are intentional exact comparisons ported from CGAL
  - `panic` 5 workspace-wide (`libcgal` only)
  - `missing_panics_doc` 5
  - the rest 7 or fewer

**Possible conflicts with the parallel agents**
- `Cargo.lock` gains proptest and nine small crates (bitflags, chacha20, core_detect, cpufeatures, rand, rand_core, rand_xorshift, regex-syntax, unarray). Regenerate it on conflict.
- `libsimulator/Cargo.toml` gains a `[dev-dependencies]` section and one `[[test]]` entry before `reference_vectors`. `libfloorfield/Cargo.toml` gains a dev-dependency. The root `Cargo.toml` gains lints and `[profile.checked]`.
- `libsimulator/src/lib.rs` and `libfloorfield/src/lib.rs` gain crate attributes; `libcgal/src/lib.rs` and `python_bindings_jupedsim/lib.rs` gain `#![warn(clippy::unwrap_used)]`.
- New simulator code must satisfy `unwrap_used`, `expect_used` and `panic` outside tests (build fails under `-D warnings`), plus the other new lints and `cast_lossless`.
- Small edits to existing files: 2 lines in `libsimulator/tests/unit/test_simulation.rs` (around lines 310-311), and cast edits in `libfloorfield/src/{geometry,multi_region,fsm}.rs`.
- New files: `clippy.toml`, `deny.toml`, and `.github/workflows/rust-port.yml` (the new step and the new `deny` job).
- The property tests use public APIs of the simulator (`Simulation`, `GeometryBuilder`, `SegmentGrid`, `NeighborhoodSearch`, `FmtDouble`, `Polygon`). Renames or signature changes by the other agents will break them to compile, especially `simulation.rs` (the Tordeux2016 constructor, `add_agent`, `add_stage`/`add_route`, `agents_in_range`, `reroute_to_location`).

---

## Brief

Add checks that Rust makes cheap to JuPedSim (pedestrian simulator, core ported from C++ to Rust). Work in the git worktree /Users/kkratz/workspaces/jps/worktrees/rust-tooling (branch rust-tooling, own copy of the CGAL submodule). Two other agents change the core at the same time in sibling worktrees (operational models; ids and indices), so do not refactor production code; new files and small additions only.

Read RUST-PORT-DESIGN.md, RUST-PORT-LOG.md (deviations V*, C++ findings C*, plan at the end), CONTRIBUTING.md and .github/workflows/rust-port.yml first.

Goal
1. `#![forbid(unsafe_code)]` in libsimulator and libfloorfield (both have none).
2. A Cargo profile for tests that is optimised but has overflow checks and debug assertions (e.g. `[profile.checked]` inheriting from release), and a CI step in rust-port.yml that runs the tests with it. `cargo test --release` stays. All 538 tests passed in a trial of this.
3. Property tests with `proptest` as a dev-dependency, where generated input tests more than the existing examples and C++ recordings. Candidates, use judgement: the neighbourhood grid against brute force; the segment grid (`intersects_any`, cells of a segment, distance queries) against brute force, including walls exactly on multiples of 4 m and long ones; `FmtDouble` (parses back to the same bits); polygon containment and orientation invariants; geometry builder: any input, however odd, gives a geometry or an error, never a panic, a hang or an abort; `interior_point` in libfloorfield lies inside; simulation: random valid sequences of operations keep simple invariants (agents in their region, ids ascending, counts consistent), and the same sequence twice gives the same bits. Keep run time in the normal test run small (below about 10 s in total in release), fixed seed by default for reproducible CI, and a way to run many more cases. Check that each property can fail: break the code temporarily and see the test catch it; report that. Do not commit breakages.
   If you find a real bug: minimal reproduction, do not fix it, report it; commit the test as `#[ignore = "..."]` only if it would fail.
4. Licences and advisories: cargo-deny configuration (deny.toml) and a CI step, using the official action or `cargo install --locked`. The project is LGPL-3.0-or-later; list the licences in use and allow exactly those that are compatible. Run it locally, installing cargo-deny into your scratch directory (`cargo install --root <dir>`), not system-wide.
5. Clippy: look at lints beyond the default worth having for this code base (e.g. cast lints, `unwrap_used`/`expect_used`/`panic`/`indexing_slicing` outside of tests, `float_cmp`, `missing_errors_doc`). Try them, count the hits, and turn on only those that need few, sensible changes; report the numbers of the others.
6. Mention the new commands briefly in CONTRIBUTING.md.

Binding rules
- Behaviour of the production code unchanged; existing tests not weakened.
- Comments only where they explain a why, plain short English.
- Commit in sensible steps, hooks active (`source ../rust-port-build/.venv/bin/activate` puts pre-commit on the PATH; do not install anything into that venv), never --no-verify. Last line of each message: `<attribution line>`. Do not push, do not touch other worktrees or branches, do not use git stash (shared with the owner's checkout). Do not edit RUST-PORT-LOG.md.
- Scratch directory: /private/tmp/claude-501/s/106087972728/scratchpad/i3. At most 4 build jobs (`cargo -j4`), the machine is shared. For cargo set PYO3_PYTHON=/Users/kkratz/workspaces/jps/worktrees/rust-port-build/.venv/bin/python. You do not need to build the Python module.

Verify and report real output: cargo fmt --all -- --check; cargo clippy --workspace --all-targets -- -D warnings; cargo test --release --workspace (538 before); the checked profile; cargo deny check; the YAML parses. Report concisely: what was added, the properties with proof that they can fail, bugs found with reproduction, licences, lint numbers and choices, run times, anything that could conflict with the parallel work.
