# Thread sanitizer

Final report of a subagent of the port, unedited. Its brief follows the report.

TSan finds no data race in libsimulator, libfloorfield or the libcgal glue. The new job, a script, two tests and the docs are committed on branch `rust-tsan` (2 commits, hooks active, nothing pushed). I could only run it on arm64 Linux, never on x86_64. I also could not run the workflow itself.

**Commits**
- `c6fc3591d` adds the tests.
- `c403ad9de` adds the job, `scripts/ci/tsan.sh` and the CONTRIBUTING.md paragraph.
- Production sources are unchanged, and so is the CGAL submodule. All deliberate races were made in the container's copy only. The container (`jps-tsan`) and the `ubuntu:24.04` image I pulled are removed; the image list is as before.

**What runs under TSan**
- The script `scripts/ci/tsan.sh` runs `cargo test --locked --no-fail-fast -Zbuild-std --target <host>` over `-p cgal-glue --test surface -p simulator --test unit`.
- That is the whole simulator unit suite, 419 tests, not a hand-picked list. It includes the parallel step with all 7 models and worker counts 1/3/8, forks in threads, `forks_run_in_parallel`, the log callbacks, `unique_id` across threads, and the new first-use tests.
- Single-threaded targets (properties, vectors, floorfield) are left out.
- Everything is instrumented: the standard library via build-std, the Rust crates via `-Zsanitizer=thread`, and the C++ glue via clang `-fsanitize=thread` through `CXX`/`CXXFLAGS`. The nightly's own runtime is the only one linked.
- I used the dev profile (opt-level 1, debug assertions, no LTO), so Cargo.toml is untouched.
- A cold run on 2 arm64 cores with `-j1` took 7m26s in total. Of that, the surface test took 11s and the unit suite 94s. The rest is the build: std plus 8 CGAL translation units. I expect roughly 8 to 12 minutes on a 4-core runner.

**New tests** (the existing tests never had several threads query a fresh mesh at once)
- `libcgal/tests/surface.rs`, `threads_that_query_a_new_surface_at_once_agree`: 4 threads start together behind a barrier on a fresh 40x40 grid. Each runs `ShortestPathTree::new` plus `trace`, `first_hit_below` and `faces_on_vertical_line`, and the results are compared with a single-threaded run. `ShortestPathTree::new` is what builds CGAL's lazy kd search tree.
- `libsimulator/tests/unit/test_shared_geometry.rs` has four tests:
  - Threads ask a fresh `u_stair` geometry at once: locations, near-z, walls in range, sight, clearance, shortest path, heading.
  - The same on a fresh 30x30 flat floor.
  - Geometries built from one `Surface` in threads.
  - Simulations (2 workers each) that start on one fresh geometry in threads, compared bit for bit.
- The mesh size matters. At 24x24 the racy window was too short to detect anything, at 40x40 it was found in 6 of 6 runs, and a 64x64 grid under TSan took over 1.6 GB.
- Natively, the new tests pass in release mode on the Mac, and `clippy --workspace --all-targets -D warnings` is clean.

**Proof that the setup finds races** (all at the final test sizes, via the script)
1. Rust: in the container I removed `forbid(unsafe_code)` and added a `static mut` counter incremented in `compute_next_with`. `test_parallel_step` gave 18 reports ("Write of size 8 ... agent_generations.rs:129 by thread T1, previous write by T4") and exit status 66.
2. C++ glue: an unsynchronised `static uint64_t` counter in `Surface::first_hit_below`. TSan reported it at `surface.cpp:102`, and both the libcgal and the simulator unit targets failed.
3. The real protection: I removed `CGAL_SCOPED_LOCK(build_mutex)` in `best_hint` of `AABB_tree.h`.
   - TSan then reported races at `AABB_tree.h:877` (the `m_p_search_tree` assignment) and in `Kd_tree.h`, plus one SEGV from a double build.
   - Both new tests catch it: `threads_that_query_a_new_surface_at_once_agree` and `threads_that_ask_a_big_new_geometry_at_once_get_the_same_answers`. The simulator-level one did not catch it on its own at 4 threads on a small geometry.
   - The existing tests do not catch it.

**What was found:** no race in the clean runs (0 warnings, all tests pass). So I have no race report, minimal test or analysis to give you.

**The job `tsan` in `rust-port.yml`** (ubuntu-latest, 60 min timeout)
- It checks out with submodules, installs `nightly-2026-12-10` with `rust-src` through `dtolnay/rust-toolchain@nightly`, and runs `sudo sysctl -w vm.mmap_rnd_bits=28`. That sysctl is the usual ASLR fix and was not needed for the runtime I tested. It then runs `scripts/ci/tsan.sh`.
- The pinned nightly (rustc 1.102, LLVM 23) works with the runner's clang 18 instrumentation, which I checked in an ubuntu 24.04 container.
- There is no suppression file because none was needed.

**What to watch for on first push**
- The sysctl step failing. If it does, drop it.
- The build running out of memory. I have not tested the 16 GB runner.
- The run time.
- Any report that is a false positive from libstdc++ or CGAL internals. I saw none on arm64, but x86_64 is untested.
- The `dtolnay/rust-toolchain@nightly` action with the `toolchain:` input and `rust-src`.

**Local arm64 quirks** (the script handles the first; the second is only a hint for your own machine)
- On aarch64 the std build needs `-Ctarget-feature=-outline-atomics`. Without it every TSan binary segfaults at start-up, because compiler_builtins' outline atomics are instrumented and run before TSan is initialised.
- In Docker on arm64, `--security-opt seccomp=unconfined` was set for my container (as you suggested), so I did not test without it. Every run needed `-j1`, because 2 GB of RAM got the compiler OOM-killed.

**Not covered**
- x86_64: the CI job's actual architecture. Memory-model quirks there are untested.
- libstdc++ itself is uninstrumented, so races inside it are invisible.
- Only the dev profile runs, not release or LTO.
- Only the unit suite and the surface test run, not the vectors or properties tests.
- Python bindings and the GIL handling are not covered, since that needs a TSan-built CPython.
- The checks exercise the threads in the test suite, and the 2-core container gives little real parallelism.
- Races that exist only with many cores or other timing may still be missed.

I did not touch CLAUDE.md or RUST-PORT-LOG.md.

<attribution line>

---

## Brief

Add a thread sanitizer (TSan) check to the CI of the Rust port of JuPedSim (pedestrian simulator), and find out whether it reports data races. Work in the git worktree /Users/kkratz/workspaces/jps/worktrees/rust-tsan (branch rust-tsan, own copy of the CGAL submodule). Another agent changes libsimulator and libfloorfield sources in a sibling worktree: do not change production sources; CI files, build.rs of libcgal if needed, tests and docs are yours.

Background: libsimulator (Rust, no unsafe) steps agents on several threads (libsimulator/src/workers.rs, agent_generations.rs, tests in tests/unit/test_parallel_step.rs and test_fork.rs). The only `unsafe impl Send/Sync` are in libcgal (C++ glue over CGAL, compiled by libcgal/build.rs through cxx), above all `Sync` for the mesh in libcgal/src/surface.rs, which rests on CGAL guarding lazily built data with a mutex (CGAL_HAS_THREADS). So the C++ part has to be instrumented as well, not only the Rust part: that is where a race could be.

Wanted
1. Run the relevant tests under TSan on Linux: nightly Rust with `-Zsanitizer=thread -Zbuild-std --target ...`, the glue with clang and `-fsanitize=thread` (e.g. via CXX/CXXFLAGS understood by the cc crate; LTO probably has to be off, use a profile or environment variables rather than changing the release profile). Choose tests that really use threads: parallel step with all models, several simulations in threads sharing one geometry, forks in threads, first use of the lazily built structures of one geometry from several threads at once. If no existing Rust test makes several threads query the same mesh for the first time (walls in range, shortest paths, nearest point / snapping to the surface, location lookup), write one.
2. Prove that the setup finds races: a deliberate race in Rust code and one in the C++ glue, temporarily (e.g. removing the mutex protection or adding an unsynchronised counter), must be reported. Do not commit them.
3. A job "Thread sanitizer" in .github/workflows/rust-port.yml on ubuntu-latest, limited to what is needed, with reasonable run time, a pinned nightly, and a suppression file only if unavoidable (each entry with its reason).
4. One or two sentences in CONTRIBUTING.md on how to run it locally on Linux.

Local machine: macOS on arm64. Docker is available (`docker`, runtime colima is running, arm64 Linux, mounts below /Users work, below /private/tmp do not). Work in throwaway containers, copy sources into the container (do not write build output into the worktree), and remove the containers and images you pulled at the end. Do not start, stop or reconfigure colima. TSan on arm64 may need `--privileged`/`--security-opt seccomp=unconfined` because of ASLR (vm.mmap_rnd_bits): use it for your container only, and handle the same problem in the CI job.
You cannot run the GitHub workflow yourself: do not push. I will push and look at the result, so tell me what to watch for.

Rules: commit in sensible steps, hooks active (`source ../rust-port-build/.venv/bin/activate` puts pre-commit on the PATH), never --no-verify. Last line of each message: `<attribution line>`. No git stash, no changes to other worktrees or branches, no edits of RUST-PORT-LOG.md or CLAUDE.md. Comments plain, short, only where they explain a why. If TSan reports a real race in production code: do not fix it; give me the report, the minimal test that shows it, and your analysis.

Report concisely: what runs under TSan and for how long, the proof with the two deliberate races, what was found, the job, what it does not cover.
