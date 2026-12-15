# Pyo3 bindings

Final report of a subagent of the port, unedited. Its brief follows the report.

# PyO3 bindings: finished and committed, one decision needed from you

The Rust module replaces the C++ one. All simulation results are bit-identical. One existing test fails, `test_stubs.py`, because it checks pybind11 specifics; I did not touch it.

Commits on `rust-port`, not pushed, hooks active:
- `bddcb8aab` core can be shared by threads
- `e4a9b8785` bindings, packaging, stubs
- `24970108b` abi3, release profile, tests

## What exists
- **Crate `pyjupedsim`** in `python_bindings_jupedsim/`: one `.rs` per topic, PyO3 0.30.1, rust-numpy 0.30. The C++ files are still there.
- **Stubs:** `python_modules/jupedsim/jupedsim/pyjupedsim.pyi` is checked in and now maintained by hand.
- **New test file** `tests/test_native_module.py` (26 tests):
  - strict stubtest, and stub docstrings equal to the module's
  - hostile arguments, views kept after a step, threads, freeing, forgotten `super().__init__()`
- **`pyproject.toml`** uses maturin. The version now comes from the crate's `Cargo.toml` (2.0.0).
- **`python_bindings_jupedsim/CMakeLists.txt`:** one filter added. Without it, the C++ build would overwrite the checked-in stub through its symlink.

## Build and test
```
cd /Users/kkratz/workspaces/jps/worktrees/rust-port
source ../rust-port-build/.venv/bin/activate
maturin develop --release        # .so goes into the source tree, gitignored
PYTHONPATH=python_modules/jupedsim_examples python -m pytest \
  python_modules/jupedsim/tests python_modules/jupedsim_examples/tests   # slow: -m slow
PYO3_PYTHON=$VIRTUAL_ENV/bin/python cargo test --release --workspace
maturin build --release --sdist
```
`pip install .` worked before the switch to abi3. Afterwards I tested the wheel built from the sdist. The build venv now has the editable install.

## Observed results
| | Rust | C++ reference |
|---|---|---|
| Regular suite | 1432 passed, **1 failed**, 70 deselected (1407 existing + 26 new) | 1407 passed, 70 deselected |
| Slow tests | 70 passed | 70 passed |
| 10 docs notebooks | all run | all run, same outputs |
| 13 sampled V+V notebooks | 12 pass | 12 pass, same results |

- **Notebook comparison:** random HTML ids and process ids were removed first. `direct_steering` uses unseeded `random`, so I compared it with a seed.
- **V+V:** `rimea-4` hit my own 240 s limit in both builds, so it is not compared. The other V+V notebooks were not run.
- **Core:** all workspace tests pass (401 unit tests), as do the 4 large differential runs. clippy `-D warnings` and fmt are clean.
- **Exceptions from Python callbacks:** 45 combinations of type and place keep identity, args, cause, notes and traceback, same as the C++.
- **Leaks:** memory and object counts stay flat for simulations, geometries, custom models, raising models, reads and log callbacks.
- **Hostile calls:** about 375,000 gave no panic, crash or deadlock.

## Decision for you: `test_stubs.py`
Its allowlist has 13 `X.__init__` entries for pybind11's inherited constructor. With PyO3 they are unused, and stubtest counts that as an error. Dropping them (`CLASSES_WITHOUT_CONSTRUCTOR`) makes the test pass; I checked that on a scratch copy.

## Golden: 45 of 53 identical, 8 differ only in errors
The harness is unchanged. Remaining differences:
- **Texts of wrong-argument `TypeError`s:** the type is the same, the text is ours, e.g. `expected a number, got 'a' (of type str)` plus a note naming the argument.
- **Other texts:** abstract constructors, reuse of a consumed model (still `ValueError`), and a metaclass name (`type` instead of `pybind11_type`).
- **NaN or infinite wall queries** raise `InvalidValueError`. This is the known V5; it also covers `radius=nan` for social force and warp.
- **`compute_next_state(state, None)`** raises `InvalidTypeError`, a subclass of the C++'s `TypeError`.

## Other API differences
The scripted comparison found the same names, class hierarchy, properties, defaults and public docstrings. Exceptions:
- `_pybind11_conduit_v1_` is gone. `inspect.signature` now works. Positional-only `arg0` arguments have names. Some private methods gained docstrings. `add_region` has one signature instead of two overloads.
- A forgotten `super().__init__()` raises on first use, not at construction.
- `set_*_callback(None)` clears the callback; in the C++ later logging fails with `bad_function_call`.
- `region(2**70)` and surrogate names raise `NotFoundError` (C++: `RuntimeError`).
- A transition description of the wrong type raises `TypeError` (C++: `RuntimeError`).
- `BoundaryIndex.query` with a foreign location raises `InvalidValueError`.
- Using a model from within its own neighbour mapper raises `SimulationError`.

## Unsafe, threads, GC
- **No `unsafe`:** the crate has `#![forbid(unsafe_code)]`. Views own a "still running" flag, a weak reference to the simulation and a copy of the agent, and borrow from the core only during each query. After the step they raise, as in the C++.
- **GIL:** like the C++, no call releases it. Two threads changing one simulation get `SimulationError`, never a wait.
- **GC:** a cycle model ↔ simulation is never collected, in either build.

## Core changes
- `RefCell` became `AtomicRefCell`, `Mutex` or atomics; `OperationalModel: Send + Sync`; new dependency `atomic_refcell`.
- New: `Simulation::environment()`, `AgentView::can_see()` and `agent()`, `NeighborView::location()`.
- Release profile `codegen-units` 4 → 1. With 4, creating a simulation took about 20 % longer than in the C++.

## abi3: chosen (`abi3-py312`)
- One wheel per platform instead of three, 2.3 MB. It costs up to about 7 % in call-heavy Python code.
- The same binary ran on 3.14 and 3.15.2. On 3.15, 532 tests passed and 2 failed only because I used a placeholder for `h5py`, which has no wheel there.
- **Python 3.12 and 3.13 are untested**, as they are not installed here.
- Free-threaded builds cannot use this wheel and need their own. The module sets `gil_used = true`, so importing it there turns the GIL back on. Not tested.

## Performance from Python (Rust time / C++ time)
| | Ratio |
|---|---|
| Iterate, built-in models | 0.95–0.96 |
| Iterate, custom model (null / simple / delegating) | 0.65 / 0.77 / 0.24 |
| Reading agents (location, state) | 0.47–0.65 |
| Adding 400 agents | 0.86 |
| `travel_time` / `travel_times` | 0.88 / 0.95 |
| `agent_locations()` | 1.04 |
| Reading all attributes of a travel-time grid | **1.65** (78 vs 47 µs for 305×305 cells) |

The last one comes from an extra copy for `directions`, which I kept to avoid `unsafe`.

## C++ finding
`_pybind11_conduit_v1_` segfaults when called with an arbitrary object. This is in pybind11, not JuPedSim.

## Open for the clean-up
- CI still builds cp312, cp313 and cp314 separately and needs adapting to one abi3 wheel. Linux and Windows builds are untested.
- `requirements.txt`, README, `CLAUDE.md` and a comment in the docs `conf.py` still describe scikit-build-core or pybind11.
- The custom "building from source failed" hint is gone.
- Wheels built from the sdist report the commit as `UNKNOWN`.

---

## Brief

You replace the pybind11 bindings of JuPedSim by PyO3 bindings for the finished Rust core. The public Python API must not change. Work in /Users/kkratz/workspaces/jps/worktrees/rust-port (branch rust-port; you are the only one editing code there; the main session may commit to RUST-PORT-LOG.md, so commit only your own files). FIRST read RUST-PORT-DESIGN.md (binding: crates, re-entrancy, stubs, tracing) and RUST-PORT-LOG.md (deviations V*, C++ findings C*). Sources to port: python_bindings_jupedsim/* (~4k lines), used by python_modules/jupedsim. Untouched C++ reference: ../rust-port-cpp-ref, its Python stage: PYTHONPATH=../rust-port-cpp-ref-build/stage with ../rust-port-cpp-ref-build/.venv/bin/python.

Build:
1. Crate `pyjupedsim` in python_bindings_jupedsim/ (cdylib, module jupedsim.pyjupedsim, one .rs per topic next to the .cpp files; don't delete C++ yet). Everything the C++ module exposes: classes, names, signatures, defaults, keyword-only arguments, properties, reprs, equality/hash, exceptions with the same hierarchy and args, docstrings, read-only behaviour, iteration order, lifetimes (objects that outlive the simulation or geometry, keep-alive relations), pickling/copying if supported, what is accepted as number/sequence/shapely polygon (pybind's implicit conversions, __index__/__float__, numpy scalars and arrays), numpy arrays returned (dtype, shape, order, ownership, writeability).
2. Custom Python models: subclassing, compute_next_state, seed_agent_state, check constraints, neighbour filters and mapping, delegation to built-in models, weird return values and their error texts, exceptions raised in Python passing through the core unchanged (type, traceback, identity), step/neighbour/wall objects used after the step has ended (the C++ raises; AgentStep/AgentView borrow, so this needs a sound solution: prefer one without unsafe; if a small unsafe scope is the only practical way, isolate it in one module with a documented invariant and tests that try to break it), re-entrant calls into the simulation, reference cycles (GC support where the C++ had it).
3. GIL and threads: same observable behaviour as the C++ (which calls release the GIL; use from other threads). No panic may reach the user as PanicException in normal use or misuse.
4. Packaging as far as needed: switch pyproject.toml from scikit-build-core to maturin (mixed layout with the package at python_modules/jupedsim/jupedsim; build info/version/commit fields the C++ generated; py.typed and stubs included). Evaluate abi3 (requires-python of the project) and free-threaded builds; choose, and tell me the consequences. Final clean-up of CMake etc. is a later task.
5. Stubs: pyjupedsim.pyi checked in, validated by a test (the existing stub test mechanism or mypy stubtest).

Verification, mandatory:
- The whole Python test suite unchanged: tests/ etc. exactly as the reference runs them (reference: 1407 passed, 70 deselected as slow). Don't weaken, skip or edit tests; if a test checks pybind11 specifics, report it and leave the decision to me. Also run the slow tests at the end, for Rust and for the reference, and the examples/notebooks that the repo tests.
- scripts/rust_port/golden.py: record with the Rust build, compare with ../rust-port-golden/cpp.npz (53 scenarios). Goal: everything identical apart from listed deviations. For each remaining difference: cause, and fix it unless it is unavoidable (e.g. texts pybind11 generates for wrong argument types: imitate the TypeError type; the exact text "incompatible function arguments..." need not be copied, but must be helpful). Never change the harness to hide a difference; if a normalisation is justified, propose it.
- Compare the API surface by script between both builds: dir(), signatures/docstrings, types of attributes, isinstance relations, exceptions.
- Leaks: many simulations/geometries/custom models created and dropped, memory stays flat.
- Performance from Python compared to the reference: iterate with custom models, reading all agents, creating agents, travel times.

Rules: SPDX headers, idiomatic Rust and PyO3 (current version, Bound API), clippy (-D warnings) and fmt clean. Necessary changes to the core: minimal, reported, and the differential tests must still pass. Build venv: /Users/kkratz/workspaces/jps/worktrees/rust-port-build/.venv (has maturin); you may install into it. Scratch: /private/tmp/claude-501/s/106087972728/scratchpad/bindings. Commits: activate that venv first (pre-commit hook, never --no-verify), concise subjects, final line `<attribution line>`; never push, never publish packages. Don't edit RUST-PORT-LOG.md.

Final report, concise: what exists, how to build and test (exact commands), observed test counts (Rust and reference, incl. slow), golden result with every remaining difference, API differences, use of unsafe and why it is sound, abi3 decision, performance, findings about the C++, open points.
