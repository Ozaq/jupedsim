# Review 2 port

Final report of a subagent of the port, unedited. Its brief follows the report.

## Verdict

I found no behavioural defect in the port. On macOS arm64, everything I ran on both builds gave the same results, including error paths, id sequences, odd values, callbacks, threads and object lifetimes. The only differences were the logged ones plus three harmless ones (finding 7).

What is wrong lies around the code: the CI gate ignores error messages, the CI stops running at merge, and the strongest tests run on one platform only. A small team can live with the core. The bindings are the real cost, and the pybind11 question (open item 5) should be decided before merging.

Nothing in the owner's repository, worktrees, reference or its build was changed. My scripts and outputs are in `/private/tmp/claude-501/s/106087972728/scratchpad/review2/exp`.

## Findings, by severity

**1. Medium: the parity gate ignores error texts and base classes.**
- Where: `/Users/kkratz/workspaces/jps/worktrees/rust-port/scripts/rust_port/check_parity.py:92-95`. When both builds raise, only the class name is compared. `.github/workflows/rust-port.yml:216-217` runs the stricter `golden.py compare` with `|| true`, so `check_parity.py` alone decides.
- Reproduction: `/private/tmp/claude-501/s/106087972728/scratchpad/review2/exp/hole.py` replaces the text and cuts the bases of 1,909 JuPedSim errors in a Rust recording. `check_parity.py` still prints "219 arrays and 25 logs compared, 0 differ".
- It hides nothing today. Of 2,222 error entries (groups queries, custom, routes, steering), 1,933 are identical including text and bases. The other 289 are 284 `TypeError` texts (V10) and 5 logged ones (V5, V10, V11).
- C++: not applicable.
- Fix: compare text and bases unless both are `TypeError` or the label is listed.
- Related: line 90 skips four labels entirely; line 73 reorders vertices on every platform, not only where C12 applies.

**2. Medium: the port's CI stops at merge.**
- Where: `.github/workflows/rust-port.yml:3-9` triggers only on pushes to `rust-port*` branches and manual dispatch. There is no `pull_request` and no master trigger.
- Open item 1 names `cibuildwheel.yml`, but not that fmt, clippy, cargo test, pytest and parity stop too.
- Also: no wheel or pytest job on macOS (lines 55, 86), and `vectors` runs only on Linux with clang (line 132).
- Fix: add the triggers before merging.

**3. Medium: the four vector tests are ignored off arm64 macOS.**
- Where: `libsimulator/tests/geometry_vectors.rs:406-410`, and the same in `model_vectors.rs`, `reference_vectors.rs`, `simulation_vectors.rs`.
- On Linux, Windows and Intel Macs `cargo test` skips them. Running them there needs a recording from a C++ build of 471f1ef12.
- Open item 4 says renewal needs the C++; it does not say that developers on Linux have no core-level parity test locally.
- Fix: at merge, commit recordings per platform made with the Rust version, once CI has shown parity.

**4. Low, not reproduced: two bridge functions can abort the process.**
- Where: `libcgal/src/predicates.rs:14-15`. `orientation` and `coplanar` are the only bridge functions without `Result`, so a C++ exception there would abort. They receive exactly the unusual inputs (non-finite, below 1e-70, at or above 1e90).
- In a temporary test, NaN, infinities, 1e200 to 1e300, `f64::MAX` and denormals all returned normally.
- C++: an exception became a Python exception.
- Fix: declare both with `Result`.

**5. Low: `geometry_vectors.rs:450-457` does not compare where the C++ recorded `!`.**
- The Rust answer is only counted there. In the committed data that is 2 lines (the C10 marker), so nothing is hidden now.
- Fix: assert the expected set.

**6. Low: three log entries say more or less than the evidence.**
- C3 says "same agents". For `inf` and 1e300 the C++ returns `[]` after about 40 s (signed overflow); Rust returns the agents at once.
- V9 is "per the agent". I repeated it on 200,000 random polygons: 198,820 bit-identical, `geo` hung on 5 and panicked on 47, 3 differ. Two of the three are self-touching polygons. The third is a simple polygon with a `-0.0` coordinate, where `geo` silently returns a vertex and the port an interior point. The log does not name this kind of failure, and the in-crate test has 5 shapes.
- V7 says "520 m or more". Per C10 the C++ on Linux differs from 60 m, so the deviation is far more common there than the headline suggests.

**7. Low: differences I saw that are not logged, all harmless.**
- `Region` gains `__lt__`, `__le__`, `__gt__`, `__ge__`, `__ne__`; ordering still raises `TypeError`.
- The Python `Geometry` object stays alive as long as its simulation does (C++: collectable).
- No Perfetto lines on stderr.

**8. Low: the trace temp file grows without limit.**
- It grows 516 bytes per iteration (C++: 279, capped at 8 MB). Both versions leave the file behind if the process ends without `dump_traces`. Four such files of about 8 MB from other runs lie in the temp directory.
- V4 covers the missing cap only.

**9. Low: stale documentation.**
- `libfloorfield/DESIGN.md:8` admits sections 3 and 7 are outdated; line 257 says 69 tests, 76 run.

## Checked and found correct

**Run on both builds, identical unless noted:**
- Golden groups queries, custom, routes, steering: 219 arrays, 25 logs.
- Golden group models: 21 scenarios, 190 arrays.
- About 100 probes of error paths, ids after failures, two simulations, stale handles, closed simulation, odd `dt`.
- Custom-model re-entrancy, a failing step and the state left behind, 11 bad return values, 4 threads.
- 15,000 numbers and 3,000 points in error messages.
- Class surface, equality, hash, copy, pickle, repr, array dtypes.
- 120 range queries from 1 m to 1500 m, across the 64-cell shortcut.
- Tracing API (the Rust trace is well-formed protobuf), timers, floor field options, 18 kinds of speed-field arrays.
- Lifetimes of handles after the simulation or geometry is dropped; no memory growth over 300 simulations.
- Geometry fuzz: 300 seeds, then 1,300 seeds with 949 geometries built and several hundred short simulations over 7 models.

**Run on the port only, all passing:**
- `cargo test --release --workspace`, `cargo fmt --check`, `cargo clippy -D warnings`.
- 29 pytest files that use the native module, including stubtest: 672 passed, 1 skipped.
- `maturin sdist` (32 MB, no stray binaries), and a wheel built from the unpacked sdist.

**Read side by side with the C++, equivalent:**
- Geometry: `geometry_builder`, `validation`, `region_split`, `projected_boundary`, `boundary_index`, `segment_grid`, `clearance_field`, `location` and the straight walk, `geometry/mod.rs`.
- All of `libcgal`; `predicates`, `surface_mesh`, `kernel`, `line_segment`, `mathematics`.
- Models: collision free speed, Tordeux, motivation, centrifugal force, social force, `agent_rng` (against the Boost sources).
- `agent_view`, `neighborhood_search`, `simulation`, the decision systems, routes, stages, both routing engines.
- `fmt`, `error`, and the `libfloorfield` diff against `geo`'s source.

**Read, sound:**
- Every `unsafe` (only in `libcgal`; the shortest-path tree keeps its surface alive).
- No `unwrap`, `expect` or `panic` outside tests.
- The GIL is never released; locks are released before callbacks.

## Not covered

- Linux, Windows, Intel Mac: everything above is macOS arm64.
- Performance, free-threaded Python, the slow, V+V, notebook and website tests, the golden groups large and scenarios, `cibuildwheel`.
- Read only in part: the anticipation model, the warp driver's step function, `conversion.rs`, the binding files for routing, geometry, region, transition, trace and the model wrappers.
- Not read: `tracing.rs` and `timing.rs` (exercised only), `polygon.rs`, `aabb.rs`, `ellipse.rs`, the stub file itself, `golden_scenarios.py`, the C++ generators, most unit test bodies.

## Maintainability

**For:**
- The core is a file-by-file translation of the same size (12.9k against 12.7k lines) with the same names. Whoever knew the C++ finds their way.
- Errors are explicit `Result`s; crashes and hangs of the C++ are exceptions now.
- 402 unit tests against 368, ported by name.
- One build command, which also worked from the sdist.

**Against:**
- The bindings are 5.0k lines plus 2.2k of hand-written stubs (C++: 3.9k, stubs generated). They contain a private framework (`conversion.rs`, `late.rs`, the state cells, the callback views) that exists mostly to imitate pybind11. Every API change touches Rust, the stub and a docstring test.
- `simulation.rs` grew from 713 to 1,073 lines for borrow and re-entrancy bookkeeping the C++ did not need.
- The bit-identity machinery turns into a burden at the first deliberate model change: the `{fmt}` tie rule, the fixed operation order, the Boost generators, recordings from a C++ build that will be gone.
- C++ stays: 1.3k lines of glue, vendored CGAL and Boost, and a C++20 compiler to build.
- An own 1,100-line trace writer, and 77 crates in the lock file.
- Nobody on the team wrote this code, and at least one person must know Rust and PyO3 well.

---

## Brief

Review a complete port of the pedestrian simulator JuPedSim from C++ to Rust. The project owner asked for this review of the whole port. You did not write it. They want to know what is wrong with it and whether their small research team could live with this code. A review that only confirms is worthless, and so is one padded with nits.

Where
- The port: git repository worktree /Users/kkratz/workspaces/jps/worktrees/rust-port, review commit d2717f322 (branch rust-port). Crates: libcgal (C++ glue over CGAL through cxx), libfloorfield (was Rust before the port; only `git diff 471f1ef12 d2717f322 -- libfloorfield` is new), libsimulator (the core), python_bindings_jupedsim (PyO3 bindings). Python package: python_modules/jupedsim. File structure follows the C++.
- The C++ original, commit 471f1ef12: /Users/kkratz/workspaces/jps/worktrees/rust-port-cpp-ref, built in ../rust-port-cpp-ref-build. Python on it: `PYTHONPATH=/Users/kkratz/workspaces/jps/worktrees/rust-port-cpp-ref-build/stage /Users/kkratz/workspaces/jps/worktrees/rust-port-cpp-ref-build/.venv/bin/python`.
- RUST-PORT-DESIGN.md: the design. RUST-PORT-LOG.md: goals and answers of the owner, decisions (D*), known deviations (V*), known bugs of the C++ (C*), an earlier partial review, what was tested. Known entries are not findings, unless an entry is wrong, incomplete or its consequence is understated; do check the ones that matter.

Goals the owner set: bit-identical results to the C++ (exceptions logged with cause); public Python API and its tests unchanged; C++ gone except CGAL glue; same structure as before but idiomatic Rust; no new features or parallelism; bugs of the C++ reproduced and logged, except crashes, hangs and undefined behaviour.

Rules
- Read-only towards the repository, its other worktrees, the reference and its build: no edits, builds, commits, stashes or branch operations there. Another process is editing /Users/kkratz/workspaces/jps/worktrees/rust-port-ci and measuring performance on this machine. The git directory is shared with the owner's checkout.
- To build and experiment, make your own copy below /private/tmp/claude-501/s/106087972728/scratchpad/review2 (`cp -Rc`, without `target`; make sure it is at d2717f322), with its own CARGO_TARGET_DIR and Python venv (uv is available; /Users/kkratz/workspaces/jps/worktrees/rust-port-build/.venv shows the needed packages, do not modify it). Limit builds to 4 jobs (`cargo -j4`), and do not run long benchmarks.
- Nothing is pushed, posted or sent anywhere. Do not start further agents. No system-wide installs.

Cover the whole port; the earlier review read only a part. Read completely, side by side with the C++ original, at least what it listed as not read: geometry_builder, validation, region_split, projected_boundary, the collision free speed, Tordeux, motivation, anticipation and centrifugal force models, the libfloorfield changes, and a good sample of the tests. Then the rest. Look for:
1. Differences in behaviour that bit-for-bit comparison on recorded and random inputs would miss: rare branches, error paths and the state they leave behind, degenerate geometry, boundary values, order of evaluation and iteration, NaN and signed zero, integer conversion and overflow, differences between release and debug, dependence on the platform, id handling, behaviour across several simulations in one process.
2. Soundness: every `unsafe`, the cxx bridge, `Send`/`Sync`, lifetimes of objects held by Python, C++ exceptions crossing the bridge, panics or aborts reachable from Python, deadlocks, behaviour with threads.
3. The comparison itself: could scripts/rust_port (generators, golden.py, check_parity.py with its list of tolerated differences), the Rust vector tests or the CI workflow .github/workflows/rust-port.yml hide a real difference? Are there parts of the code nothing compares or tests? Is any claim in the log stronger than its evidence?
4. Design and maintainability: structure, readability for people who know C++ and Python better than Rust, duplicated or dead code, unnecessary complexity, size of the binding layer, hand-written stubs and trace writer, CGAL glue, error design, dependencies, comments and docs that are wrong or will go stale.
5. Packaging, sdist, build scripts, documentation for building and contributing.

Verify each finding before you report it: reproduce behavioural ones with a small script or test against both versions, otherwise give the exact code path. Mark what you could not confirm. Performance is being looked at separately; mention only what strikes you while reading.

Report in concise, plain English:
- Verdict in a few sentences.
- Findings ranked by severity; for each file:line, what is wrong, how it shows (with the reproduction), whether the C++ has it too, suggested fix.
- What you checked and found correct, one line each, with what you ran versus only read.
- What you did not cover.
- Your judgement on maintainability with the strongest arguments on both sides.
