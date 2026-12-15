# Python tests and parity

Final report of a subagent of the port, unedited. Its brief follows the report.

The C++ core is removed. Cargo and maturin now build everything, and only `libcgal/` is still C++. Everything below marked "ran" I executed; "infer" is my reading of the files. Seven commits sit on `rust-port` (hooks active, no --no-verify, <attribution line>, the user's explicit trailer rather than the attribution reminder's [model] line). Nothing is pushed.

## Commits (base 1cabe23f0)
- 866cc67eb Remove the C++ core, its bindings and its tests
- b813d77c5 Remove the vendored dependencies of the C++ core
- e9e5a1784 Include what the glue uses
- df32fbe09 Reduce CMake to the website, tooling tests and glue checks
- 81e9e3b24 Package with maturin only
- 94614ca3d Describe the Rust build in the docs
- 0f3c25944 Fix remaining references to the build stage and GoogleTest

Overall: 238 files changed, 339 insertions, 305,904 deletions.

## What was removed
- **C++ sources:** 24,995 lines in 183 deleted files (17,891 `.cpp`, 6,699 `.hpp`, 404 CMake). They were in `libsimulator/{src,test,benchmark}`, `libcommon/`, `python_bindings_jupedsim/`, `tools/`, plus the CMake files of `libsimulator`, `libfloorfield` and the bindings.
- **Vendored deps, about 26 MB in the tree:** submodules `third-party/{benchmark,corrosion,fmt,googletest,pybind11}` (13 MB) and `third-party/perfetto` (11 MB, 3 files, 280k lines). `.gitmodules` now lists only CGAL.
  - I used `git rm` only. No `deinit`, no edits to the shared git config, nothing deleted under the shared `.git/modules`.
  - Left in `third-party`: `boost-1.91.0` (207 MB), `cgal` (378 MB), `.clang-tidy`.
- **CMake:** `cmake_modules/`, and in `cmake_templates` `build_info.hpp.in`, `run-pythontests.*` and `unix_env.in`. Only `build-website.unix.in` remains.

## C++ left (git-tracked, outside third-party)
- `libcgal/src`: 18 files, 2,414 lines.
- `scripts/rust_port`: 5 files, 3,710 lines (`geometry_vectors.cpp`, `model_vectors.cpp`, `reference_vectors.cpp`, `simulation_vectors.cpp`, `random_models.hpp`).

## Decisions
- **Point 1 (nothing still needs the C++):** the libcgal includes, `build.rs` files, `include_str!` uses and the `scripts/rust_port` generators do not need the deleted code. The `*_vectors.sh` scripts compile their own `.cpp` against the reference build's `compile_commands.json`, so they already pointed at `../rust-port-cpp-ref`.
  - I added a header note to all four `*_vectors.sh` saying the C++ core only exists in `../rust-port-cpp-ref`, built in `../rust-port-cpp-ref-build`. `scripts/rust_port/README.md` got a short section on this.
  - Ran: `reference_vectors.sh`, `geometry_vectors.sh`, `model_vectors.sh` and `simulation_vectors.sh` against `../rust-port-cpp-ref-build` produce output byte-identical to `libsimulator/tests/data/*_vectors.txt` (`cmp`).
- **Point 3 (`tools/remesh.cpp`): removed.** Nothing in docs, scripts or V+V uses it, and the Python API has no mesh-file reader. A port would need new CGAL glue (isotropic remeshing, sharp-edge detection, edge splitting) plus OBJ I/O. It stays in history (1f7a77173) and in `../rust-port-cpp-ref`.
- **Point 4 (`libsimulator/benchmark`): removed.** It held two Google Benchmark micro-benchmarks of `LineSegment::dist_to`, a comparison against a CGAL implementation. That comparison is lost. Whole-simulation timing stays with `golden.py` (the `large.*` scenarios and `compare --timings`).
- **Point 6 (commit UNKNOWN in sdist-built wheels): left as it is.** The C++ build did the same: CMake used `find_file(GITDIR .git ...)` and wrote "UNKNOWN" for all fields if it found none. The Rust `build.rs` reads `../.git` and does the same. Ran: the wheel built from the sdist reports `Commit: UNKNOWN from UNKNOWN on UNKNOWN`. A git checkout reports the real hash.
- **Point 5, config and packaging:**
  - `requirements.txt` has `maturin>=1.16,<2`, with scikit-build-core and pybind11-stubgen dropped.
  - The pyproject sdist excludes for C++/CMake are gone.
  - `.clang-tidy` is trimmed to `libcgal`.
  - `.gitignore`, `.pre-commit-config.yaml`, `.clangd`, `scripts/include_cleaner.sh` and dependabot needed no change.
  - **No cargo fmt hook** was added. The existing hooks are pinned remote mirrors, none is a local or system hook.
  - The old "missing submodules / pip install --only-binary" hint now lives in `libcgal/build.rs`. It fires on missing CGAL headers (names `git submodule update --init`), missing Boost headers, and C++ compile failure. Ran: a clone without CGAL prints it.
- **Docs updated:** README (building from source, which I ran), CONTRIBUTING, CLAUDE.md, `libfloorfield/DESIGN.md`, `RUST-PORT-DESIGN.md` (only statements that became false), an "Update:" paragraph in the coding-style note, comments in `conf.py`, `website.py` and `libsimulator/tests/unit/main.rs`, and `PYTHONPATH=<build>/stage` in 8 figure scripts and pages (now `python_modules/jupedsim`). `RUST-PORT-LOG.md` is untouched.
- **`test_stubs.py`:** comment only. It named the pybind11 metaclass as the reason for the allowlist. I ran stubtest without the allowlist: the reason is "is a disjoint base at runtime, but isn't marked with @disjoint_base in the stub". Logic and allowlist are unchanged.
- **Glue includes:** `libcgal/src/*.cpp` and `rings.hpp` got include fixes only (add used std/cxx headers, drop unused `.rs.h`) so that `check-tidy` and `check-includes` pass. They had never run over the glue. Behaviour is unchanged, and the golden compare below re-checks it.

## What CMake still does
- Top-level `CMakeLists.txt` is now `project(JuPedSim VERSION 2.0.0 LANGUAGES NONE)`. The literal line stays because `nightly.yml:74` reads it by sed. A configure-time check compares it with `python_bindings_jupedsim/Cargo.toml`.
- Targets that still work:
  - `website`, `website-fast`, `website-vv`, `website-vv-fast`. They no longer depend on a stage; the Python of the build must have jupedsim installed (`maturin develop --release`), and `cmake_templates/build-website.unix.in` and `jupedsim.org/theme/check.sh` say so if not.
  - `scripttests` and `websitetoolingtests` (`-DBUILD_TESTS=ON`).
  - `check-format` and `reformat` (over `libcgal` and `scripts/rust_port`).
  - With `-DWITH_TIDY=ON`: `check-tidy`, `tidy-fix`, `check-includes`, `includes-fix` for the glue. Configure runs `cargo build -p cgal-glue` once to find the cxx-generated headers.
- There is no `tests` umbrella target any more, so the CI call fails loudly rather than silently doing less.
- `jupedsim.org/docs/conf.py` lost its dead check for dangling stage symlinks.

## What no longer works in CI, website and V+V (not rewritten, per the task)
- `scripts/ci/gh_build_linux.sh:5-7`: `cmake .. -DBUILD_TESTS=ON -DWERROR=ON -DBUILD_TOOLS=ON`, then `cmake --build .` and `-t tests`. `WERROR` and `BUILD_TOOLS` are gone and there is no `tests` target, so the build step fails.
- `.github/workflows/cibuildwheel.yml`:
  - Job "Run tests [cxx]" (lines ~59-83) runs `gh_build_linux.sh`, so it breaks.
  - Line 69, a comment, mentions `ninja tests`.
  - Line 117, `CIBW_ENVIRONMENT_WINDOWS: CMAKE_BUILD_PARALLEL_LEVEL=4`, is dead.
  - The wheel matrix builds an abi3 wheel per OS/arch, but has several CPython entries per platform. By inference from the wheel name (`cp312-abi3`) that is the same wheel several times, and the upload names carry the Python version, so the duplicates are not flagged.
  - Line 179, `CIBW_TEST_COMMAND check_wheel_stubs.py`, still works (ran against the wheel from the sdist: "stubs present: pyjupedsim.pyi"). Its docstring (`scripts/ci/check_wheel_stubs.py:6`) still mentions pybind11-stubgen.
  - Nothing in CI or pre-commit checks Rust formatting or clippy (`cargo fmt` and clippy are not hooked).
- `scripts/ci/check_tidy.sh:9-11` (`cmake .. -DBUILD_TESTS=ON -DWITH_TIDY=ON`, then the two targets) should work. I ran the same configure and targets by hand (clang-tidy 23.1.7, rc=0), not the script itself. It needs Rust at configure time. The `tidy` job installs no Rust (infer: ubuntu-latest ships it).
- `.github/workflows/nightly.yml:74` still works, because the `project(JuPedSim VERSION ...)` line is kept. I ran its sed expression: it gives 2.0.0.
- V+V and website workflows (`nightly.yml`, `vv.yml`, `build-documentation.yml`, `docs.yml`, `www.yml`, `.github/actions/build-website/action.yml`) use `pip install .` or `".[vv]"`. These need a Rust toolchain and the CGAL submodule on the runner. Most set `submodules: true`. I did not run the workflows.
- `VV-INTEGRATION.md` and `VV-REVIEW-FINDINGS.md` still mention `ninja tests`, `ninja pythontests` and `ninja website-vv` as history. I left them.

## Test results (ran)
In `/Users/kkratz/workspaces/jps/worktrees/rust-port`, after the last commit:
- `cargo fmt --all -- --check`: clean.
- `PYO3_PYTHON=$VIRTUAL_ENV/bin/python cargo clippy --workspace --all-targets -- -D warnings`: finished, no warnings. I reran it after the last commit.
- `cargo test --release --workspace`: 536 passed, 0 failed (summed over all `test result` lines). This was before the last commit, which only changed a doc comment in `libsimulator/tests/unit/main.rs`.
- `maturin develop --release`: OK.
- `PYTHONPATH=python_modules/jupedsim_examples python -m pytest -q python_modules/jupedsim/tests python_modules/jupedsim_examples/tests`: 1433 passed, 70 deselected.
- `golden.py record`, then `compare ../rust-port-golden/rust.npz`: "53 identical, 0 different".
- `ninja check-format`, `scripttests` (6/6 DXF files) and `websitetoolingtests` (203 passed) pass. `check-tidy` and `check-includes` pass with `-DWITH_TIDY=ON`. `ninja website-fast` builds the site against the maturin-installed package ("build succeeded", pagefind indexed 70 pages). It first failed on a missing `sphinx-autoapi`, which lives in `jupedsim.org/docs/requirements.txt`, not in the top-level `requirements.txt`. I installed that file into the shared venv with `uv pip install`, which also pulled in statsmodels and similar packages.

Fresh clone in `/private/tmp/claude-501/s/106087972728/scratchpad/cleanup/fresh` (branch cloned, CGAL copied from the worktree, new Python 3.14 venv):
- `pip install -r requirements.txt` then `maturin develop --release`: 55 s. `cargo test --release --workspace` there: 536 passed. pytest there: 1433 passed.
- `python jupedsim.org/docs/cookbook/basics/minimal_simulation.py`: ran, "t = 9.4 s: 0 agents still inside".
- With an empty `third-party/cgal`: the build stops with the hint above.
- I did not run `pip install .` in the clone literally; I built the wheel via the sdist instead.

sdist and wheel:
- `python -m build --sdist` gives `jupedsim-2.0.0.tar.gz`, 32.5 MB, 22,791 entries, no top-level CMake files.
- `pip wheel` from that sdist took 58 s and gave `jupedsim-2.0.0-cp312-abi3-macosx_11_0_arm64.whl` (2.3 MB). It holds the Python package, `pyjupedsim.abi3.so` (5.5 MB), `pyjupedsim.pyi`, `py.typed`, the V+V notebooks and scenarios, the licence and an SBOM.
- Installed with `[vv]` in a new venv, the wheel imports and `check_wheel_stubs.py` passes. The repo's tests against the installed wheel: 1392 passed, 1 skipped, 70 deselected. The 41 fewer than 1433 are all `test_vv_report_ext.py`, skipped because that venv had no Sphinx. The collected test sets are otherwise identical.
- Not run: the slow tests (`-m slow`).

## Surprising or worth following up
- The sdist ships all of `third-party/boost-1.91.0/**` (18,614 files) and CGAL, which is why it is 32.5 MB. Narrowing the Boost include in `[tool.maturin]` to `include/**` would shrink it. I did not do it, because the old sdist rules had been dropped along with scikit-build.
- A `git rm -r python_bindings_jupedsim/temporary` also removed the needed `temporary/boundary_index.rs`. I restored it before committing, so it is not in any commit. A `cargo check` caught it.
- The README's Windows "Python 3.13.4" note is kept but unverified. It dates from the pybind11 era.
- Commit hashes in CI-visible places (V+V reports) will show UNKNOWN for sdist and wheel builds, as before.
- The per-worktree submodule gitdirs under `.git/worktrees/rust-port/modules/third-party/*` and the shared git config still list the removed submodules, as the rules require. The owner can clean them up later.

---

## Brief

JuPedSim's C++ core has been ported to Rust in the git worktree /Users/kkratz/workspaces/jps/worktrees/rust-port (branch `rust-port`). The port is complete and verified bit for bit; the C++ sources still lie next to the .rs files. Your task: remove the C++ implementation and its build, so that only the CGAL glue is C++, compiled by Cargo, and bring packaging and docs in line. Work directly in that worktree.

Read first: RUST-PORT-DESIGN.md (binding design), RUST-PORT-LOG.md (decisions, deviations, journal), CLAUDE.md, CONTRIBUTING.md, CMakeLists.txt, pyproject.toml, Cargo.toml.

## Agreed end state (decided by the project owner)
- C++ core, pybind11 bindings, CMake build of the core: gone. maturin/Cargo build everything. Only the CGAL glue (libcgal/) stays C++.
- Website, V+V and wheel CI targets are FOLLOW-UP work, not part of this: do not rewrite .github/workflows or scripts/ci. But do not silently break things either: list precisely what in there no longer works and why. Where the top-level CMakeLists.txt also drives website/V+V/docs targets, keep those targets working if they can work against the maturin-built package with a small change; otherwise say so. Remove only what serves the core build.

## To do
1. Before deleting a C++ file, make sure nothing still needs it: libcgal may include headers outside its folder; build.rs files; `include_str!`; scripts/rust_port generators (the *_vectors.cpp and random_models.hpp there STAY; they compile against the separate C++ reference worktree ../rust-port-cpp-ref, check that their scripts do point there); comments that refer to deleted files (fix or reword where they would dangle; a short "ported from X.cpp" is fine if it is useful).
2. Remove: C++ in libsimulator (src, test, benchmark), libcommon, python_bindings_jupedsim, libfloorfield's C++/FFI parts that only served the C++ core (its CMakeLists, cbindgen/corrosion bits, extern "C" interface if now unused), cmake_modules/cmake_templates entries only used by the core, and the submodules/vendored dependencies no longer used (corrosion, fmt, googletest, perfetto, pybind11, benchmark; verify each). CGAL and Boost headers stay.
3. tools/remesh.cpp is the only user of mesh-file reading. Check what it does and whether anything (docs, scripts, V+V) uses it. If it is used or plainly useful, port it to a small Rust binary/example with the same command line; if nothing uses it, remove it and tell me. Say which and why.
4. libsimulator/benchmark: if the benchmarks have value, port them to a Cargo bench without heavy dependencies; otherwise remove and tell me what was lost.
5. Update .gitignore, pre-commit config (clang-format still applies to the glue; consider cargo fmt only if hooks of this kind already exist in the repo's style), .clang-tidy and scripts/include_cleaner.sh, scripts/ci (leave, only report), requirements.txt (scikit-build-core/pybind11/pybind11-stubgen → maturin), pyproject excludes for files that no longer exist, README.md, CONTRIBUTING.md, CLAUDE.md, and the comment in jupedsim.org/docs/conf.py. Building-from-source instructions must be the ones that really work; run them. The old build printed a helpful hint when building from source failed because of missing submodules; keep an equivalent message if it is cheap (e.g. in libcgal/build.rs, when the CGAL/Boost headers are missing).
6. Wheels built from the sdist report the git commit as UNKNOWN. Check what the C++ build did in that case; only change it if that was better.
7. Directory layout: keep libcgal/, libfloorfield/, libsimulator/, python_bindings_jupedsim/ where they are.

## Rules
- Do not change the behaviour of the Rust code. No refactoring beyond removing what is dead after the deletion. Do not weaken or delete Rust or Python tests.
- The worktree shares its .git directory with the owner's main checkout (/Users/kkratz/workspaces/jps/jupedsim) and ../rust-port-cpp-ref. Never touch those two directories or ../rust-port-golden. Remove submodules with `git rm <path>` only. Do NOT run `git submodule deinit`, do not edit the shared git config and do not delete anything below the shared .git/modules.
- Nothing is pushed, no PR. Commit in sensible steps, hooks active, never --no-verify: first `source ../rust-port-build/.venv/bin/activate`. Commit messages: short imperative subject, reason in the body where it is not obvious, last line `<attribution line>`.
- Do not edit RUST-PORT-LOG.md; report to me and I log. Keep RUST-PORT-DESIGN.md as it is, except for statements that became false.
- Write docs in plain, short English, no marketing. Comments only where they explain a why.
- Installing the packages in the repo's own requirements files and crates in Cargo.lock into ../rust-port-build/.venv is fine; nothing system-wide.
- Put temporary files in /private/tmp/claude-501/s/106087972728/scratchpad/cleanup .

## Verify and report with real output
```
source ../rust-port-build/.venv/bin/activate
cargo fmt --all -- --check
PYO3_PYTHON=$VIRTUAL_ENV/bin/python cargo clippy --workspace --all-targets -- -D warnings
PYO3_PYTHON=$VIRTUAL_ENV/bin/python cargo test --release --workspace      # 536 passed before your change
maturin develop --release
PYTHONPATH=python_modules/jupedsim_examples python -m pytest -q python_modules/jupedsim/tests python_modules/jupedsim_examples/tests   # 1433 passed before
PYTHONPATH=python_modules/jupedsim_examples python scripts/rust_port/golden.py record --out <your tmp dir>/r.npz
python scripts/rust_port/golden.py compare ../rust-port-golden/rust.npz <your tmp dir>/r.npz   # must be identical for all 53
```
Also: a fresh local clone of the branch into your temp dir (submodules: copy third-party/cgal and boost from the worktree rather than downloading), follow the new README instructions literally in a new venv, and import + run a small simulation; build the sdist and a wheel from it, list the wheel's content, and install it into a new venv and run a few tests. The slow tests (-m slow, 22 min) need not be run.

Final report, concise: what was removed (files, lines, MB of vendored code), what is left of C++ (files, lines), decisions on points 3, 4, 6, what no longer works in CI/website/V+V with file and line, test results, anything surprising. Distinguish what you ran from what you infer.
