# JuPedSim

Pedestrian dynamics simulation: Rust core, PyO3 bindings, Python API. The only C++ is a small
glue to CGAL, which Cargo compiles. Paths are relative to the repository root.

## Layout

| Path | Contents |
|------|----------|
| `libsimulator/` | Rust crate `simulator`, the core: `src/`, unit tests in `tests/unit/`, comparisons with recorded C++ results in `tests/*_vectors.rs` |
| `libcgal/` | Rust crate `cgal-glue`, the only C++: `cxx` bridges over CGAL (exact constructions, shortest paths, visibility), compiled by `build.rs` |
| `libfloorfield/` | Rust crate (floor fields, fast sweeping); see `DESIGN.md` |
| `python_bindings_jupedsim/` | Rust crate `pyjupedsim`, the PyO3 module `jupedsim.pyjupedsim`; its stubs are checked in as `python_modules/jupedsim/jupedsim/pyjupedsim.pyi` |
| `python_modules/jupedsim/` | Python API (package `jupedsim`), tests in `tests/` |
| `python_modules/jupedsim/jupedsim/models/` | community Python models (see its `README.md`) |
| `python_modules/jupedsim_examples/` | developer example Python models (`pysocial_force`), not distributed |
| `python_modules/trame_viewer/`, `jupedsim_vis/` | separate viewer packages |
| `jupedsim.org/` | website: `www/`, `docs/`, V+V report `vv/`, shared `theme/`, tooling `tools/` |
| `scripts/` | standalone Python scripts; CI helpers in `scripts/ci/`; `scripts/rust_port/` compares with the C++ version (see `RUST-PORT-DESIGN.md`) |
| `third-party/` | the CGAL submodule and vendored Boost, headers for `libcgal/` only |

## Architecture

- **`Simulation::iterate()`**: agent removal → neighborhood search → strategical (next
  target) → tactical (routing) → operational (model) → neighborhood rebuild → clock advance
  → record reached targets.
- **Geometric primitives**: `kernel.rs` — `Point` and `Vector` are plain `f64` pairs; exact
  predicates are in `predicates.rs`. What constructs points exactly or runs a CGAL algorithm
  is in `libcgal/`. Geometry is built with `GeometryBuilder` (`src/geometry/`), mirrored in
  Python.
- **Operational models**: one folder each in `libsimulator/src/operational_models/` (social
  force, GCFM, collision-free speed V1–V3, anticipation velocity, warp driver, `custom_model`).
  Per-agent state is `GenericAgent::state`, the `OperationalModelState` enum with one
  `<Model>State` per model. Models implement
  `OperationalModel::compute_next_state(current, next, step)`; `next` starts as a copy of
  `current`. Each agent has its own seeded RNG stream (`agent_rng.rs`).
- **Custom/Python models**: `CustomModel` (Rust), driven from Python via
  `python_bindings_jupedsim/python_model.rs` and `jupedsim/custom_model.py`
  (`CustomOperationalModel`).
- **Routes** (`route.rs`): targets (stages `Waypoint`, `Exit`) connected by transitions:
  fixed, round-robin, least-targeted; the transition from `AGENT_LOCATION` picks the first
  target. An agent without a route is steered to a location (direct steering).
- **Routing**: `FloorfieldRoutingEngine` (floor fields from `libfloorfield`, Python-settable
  speed fields) and a CGAL surface-mesh shortest-path engine (`libcgal/`).
- **Floating point**: the Rust code does the same operations in the same order as the C++
  version it replaced, and its results are bit-identical. Do not rewrite a formula, use
  `mul_add`, or `f64::min`/`max` where the C++ used `std::min`/`max`.
- **Python output**: HDF5 (`hdf5_serialization.py`, writer + loader); no SQLite.

## Build

maturin builds everything (Cargo compiles the Rust and the C++ glue); CMake is not needed to
build or test the library.

```sh
git submodule update --init              # only CGAL; Boost is in the tree
pip install -r requirements.txt          # into the env you build in
maturin develop --release                # editable install into the active venv
```

- Needs a Rust toolchain (`cargo`, >= 1.88) and a C++20 compiler for the glue. Without
  `--release` the Rust code is built with `opt-level = 1`; the glue is always optimized.
- Rust changes need another `maturin develop`. Python files are used from the source tree.
- `pip install .` builds a wheel without a build dir. Reproduce pip/sdist failures in a
  **fresh** venv: a dev venv already has build deps (`maturin`, shapely) and hides missing
  ones.
- The package version is the one in `python_bindings_jupedsim/Cargo.toml`.
- `jupedsim.get_build_info()` reports the git commit; in a build from an sdist, which has no
  `.git`, it says `UNKNOWN`.

The top-level `CMakeLists.txt` only drives the website, the tests of the script and website
tooling, and the format and clang-tidy targets of the glue:

| CMake option | Default | Effect |
|--------------|---------|--------|
| `BUILD_TESTS` | OFF | `scripttests`, `websitetoolingtests` |
| `WITH_FORMAT` | OFF | `check-format`, `reformat` (clang-format 23) for `libcgal/` and `scripts/rust_port/` |
| `WITH_TIDY` | OFF | `check-tidy`, `tidy-fix`, `check-includes`, `includes-fix` (clang-tidy 23) for `libcgal/`; configuring builds the `cgal-glue` crate once to get its generated headers |
| `BUILD_WEBSITE` | OFF | `website`, `website-fast`, `website-vv`, `website-vv-fast` (UNIX; formerly `BUILD_SITE`) |

The website targets use the Python found at configure time (`Python_EXECUTABLE` in
`CMakeCache.txt`), which must have `jupedsim` installed (`maturin develop --release`).

## Tests

```sh
PYO3_PYTHON=$VIRTUAL_ENV/bin/python cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all -- --check
cargo test --release --workspace         # all crates; `-p simulator --test unit name` for one
maturin develop --release
PYTHONPATH=python_modules/jupedsim_examples pytest python_modules/jupedsim/tests python_modules/jupedsim_examples/tests
```

Tests marked `slow` (minutes) are deselected; `-m slow` runs them.

Where new tests go:

- Rust: `libsimulator/tests/unit/test_<module>.rs`, declared in `tests/unit/main.rs`; other
  crates in their `tests/` or next to the code.
- Python: `python_modules/<pkg>/tests/test_<module>.py` (pytest, `--import-mode=importlib`).
- Scripts in `scripts/`: inside the script behind `--selftest`, wired into `scripttests`.
  Pin its deps in `requirements.txt`; a missing dep fails, never skips.

## Website

`jupedsim.org/`: **www** Sphinx project (landing page, articles, notes), **docs** Sphinx
project, **vv** Sphinx project (V+V report), shared `theme/`, tooling package `tools/`
(`jps_website_tooling`, CLI `jps-website-tooling`, Python >= 3.14; subcommands
`build-website`, `versions`, `build-search-index`, `preview`, `publish`, `tag`, `resolve`).
"The website" = all of it; "www" = the root project.

- `ninja website` / `website-fast` (no notebook execution) → `<build-dir>/website`. Strict by
  default; `<build-dir>/build-website --lenient` keeps warnings.
- V+V report (not part of `website`): `ninja website-vv` runs every V+V notebook (hours) into
  `<build-dir>/vv-run/website`, then builds the report; `website-vv-fast` builds it without
  results (rows "Not run"). Both → `<build-dir>/website/vv/<version>`. CLI:
  `build-website --target vv [--vv-results DIR]` (DIR absolute with the
  `<build-dir>/build-website` wrapper), `publish vv`, `tag vv`, `versions <pages>/vv`.
- CMake runs the tooling uninstalled via `PYTHONPATH`; workflows `pip install ./jupedsim.org/tools`.
- Theme / assembled-site checks: `bash jupedsim.org/theme/check.sh --build-dir <build-dir>`.

## Code style

- **Check before reporting done:** `pre-commit run --files <changed files>` (pinned
  clang-format and ruff; same as CI), and for Rust `cargo fmt --all -- --check` and
  `cargo clippy --workspace --all-targets -- -D warnings`. Pre-commit does not cover
  clang-tidy (`ninja check-tidy`) nor Rust.
- **Rust**: rustfmt defaults, clippy clean with the lints in the root `Cargo.toml`.
- **C++** (only `libcgal/` and `scripts/rust_port/`): clang-format (LLVM base, 4-space, 100 cols, Linux braces, left-aligned pointers);
  `.clang-tidy` naming: types and template params PascalCase; functions, variables,
  constants, namespaces snake_case; private/protected members `_snake_case`, public/static
  snake_case; enumerators PascalCase; macros UPPER_CASE; acronyms lowercase (`get_aabb`).
  `#pragma once`. Files and dirs snake_case. Reference:
  `jupedsim.org/www/notes/2026-10-09-coding-style.md`.
- **Python**: ruff (config in `pyproject.toml`), 80 cols, double quotes, isort, E501 ignored.
  Supports 3.12–3.14; `py312` target flags newer-only APIs.
- **Docstrings**: Google style, public API only (modules, public classes/functions/methods):
  one-line summary, blank line, `Args:` / `Returns:` / `Raises:` as applicable
  (`name: description`, no types when annotated). None for `_private` helpers, nested
  functions, tests. Don't rewrite or strip existing docstrings.
- **License**: C++, Rust and Python sources start with
  `SPDX-License-Identifier: LGPL-3.0-or-later`; other files need none.
- **CI** (cibuildwheel workflow): `pre-commit run --all-files` and `scripts/ci/check_tidy.sh`
  (clang-tidy + include-cleaner 23).
