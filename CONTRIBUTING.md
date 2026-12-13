# Contributing to JuPedSim

We welcome contributions under the GNU LGPLv3. For a trivial fix, such as a typo,
feel free to open a pull request directly. For any other change, please discuss
your proposal with us first in [GitHub Discussions](https://github.com/PedestrianDynamics/jupedsim/discussions).

Use Discussions for questions and bug reports, too. When reporting a bug, tell us
what you expected and what happened. If possible, include a small example that
reproduces the problem.

> [!IMPORTANT]
> We require all commits with AI-generated code to be flagged with
> a git trailer naming the model and the provider's no-reply address, e.g.:
> `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`

## Building and testing

How to build JuPedSim from source is in the [README](README.md#building-from-source).
Before you open a pull request, run

```sh
pre-commit run --all-files   # clang-format for the C++ glue, ruff for Python
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --release --workspace
cargo test --profile checked --workspace   # with overflow checks and debug assertions
cargo deny check                           # licences and advisories, needs `cargo install --locked cargo-deny`
PYTHONPATH=python_modules/jupedsim_examples pytest python_modules/jupedsim/tests python_modules/jupedsim_examples/tests
```

The tests in `libsimulator/tests/properties` and `libfloorfield/tests` run generated input from a
fixed seed. To search wider, or elsewhere:

```sh
PROPTEST_CASES=20000 PROPTEST_RNG_SEED=$RANDOM cargo test --release -p simulator --test properties
PROPTEST_CASES=200000 PROPTEST_RNG_SEED=$RANDOM cargo test --release -p floorfield --test interior_point
```

A failure prints the smallest input found. Tests that stay `#[ignore]`d show a bug that is known.
