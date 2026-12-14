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

On Linux with clang, `scripts/ci/tsan.sh` runs the tests that use threads under the thread sanitizer, C++ glue included. It needs a nightly toolchain with `rust-src` (`rustup toolchain install nightly -c rust-src`; `TOOLCHAIN=nightly-2026-12-10 scripts/ci/tsan.sh` picks the one of the CI), and compiles the standard library and CGAL anew, which takes a few minutes.

## How to change an operational model

A model is a folder in [`libsimulator/src/operational_models`](libsimulator/src/operational_models).
In `social_force_model`, for example, `social_force_model_state.rs` is a table of what the model knows
about an agent, and `social_force_model.rs` contains the forces and, in `compute_next_state`, how they
add up to a step.

Some tests compare every bit of the results with recorded ones (`libsimulator/tests/*_vectors.rs`). They
fail as soon as a formula changes, even if only the order of the operations does. If that is what you
want, say so in the pull request.

## How to add an operational model

If you want to try an idea, write the model in Python first: derive it from
`jupedsim.CustomOperationalModel`. Nothing has to be compiled, and
[`python_modules/jupedsim/jupedsim/models`](python_modules/jupedsim/jupedsim/models/README.md) is a
place to share it. A model in Rust is much faster. Its methods have the same names and the same jobs as
in Python.

[`example_model.rs`](libsimulator/src/operational_models/example_model.rs) is a complete model in one
file, with tests. Start from a copy of it. Below, the new model is called `MyModel`.

### 1. Write the model

Copy `example_model.rs` to `my_model.rs` in the same folder and rename `ExampleModel` to `MyModel`
everywhere. The file has four parts:

| Part | What it is |
|---|---|
| `model_state! { ... }` | The state: what the model knows about each agent. One line per field, with its type, its default value and its name in messages. |
| `struct MyModel` | The parameters that all agents share. |
| `impl MyModel` | The forces, as functions of your own. |
| `impl Model for MyModel` | What the simulation calls: `compute_next_state` in every step for every agent, and `check_model_constraint` before an agent is added. |

`compute_next_state` gets the `current` state of the agent and a copy of it, `next`, in which it changes
what is different after the step. It returns how far the agent moves. All it can see of the world is
`step`, always relative to the agent:

| | |
|---|---|
| `step.dt` | Duration of the step in seconds. |
| `step.route_orientation()` | Unit vector along the route; zero if the agent has arrived. |
| `step.other_agents_in_range_if(r, ...)` | The neighbors within `r` meters. Each one has a `relative_position` and a `state`, e.g. `neighbor.state.radius`. |
| `step.walls_ahead(direction, half_width)` | The nearest walls in walking direction. Each one has a `distance`, a `closest_point` and a `normal` that points to the agent. |
| `step.walls_in_range(r)` | All walls within `r` meters. Exact, but much slower. |

They are explained in [`agent_view.rs`](libsimulator/src/agent_view.rs). Vectors and what can be done
with them are in [`kernel.rs`](libsimulator/src/kernel.rs).

Several threads may compute different agents at the same time. The compiler makes sure that this is safe: the
model cannot change its own parameters in `compute_next_state`, only `next`.

If the model needs random numbers, every agent has to have its own sequence. Do it like the
[anticipation velocity model](libsimulator/src/operational_models/anticipation_velocity_model): look for
`rng` there.

### 2. Make it known to the simulator

- In [`mod.rs`](libsimulator/src/operational_models/mod.rs), add

  ```rust
  mod my_model;
  pub use my_model::{MyModel, MyModelState};
  ```

- In [`operational_model_state.rs`](libsimulator/src/operational_models/operational_model_state.rs), add
  `MyModelState` to the names after `use crate::` and a line to the table at the end:

  ```rust
      MyModel(MyModelState), printed as "MyModel";
  ```

Now `cargo test --release -p simulator my_model` runs the tests of your file.

### 3. Make it known to Python

- Copy [`social_force_model.rs`](python_bindings_jupedsim/social_force_model.rs) in
  `python_bindings_jupedsim` to `my_model.rs` and adapt it. `#[pyclass]` and `#[pymethods]` make the
  class of the model, and `state_class!` the one of its state, with a line for each field:
  `desired_speed, set_desired_speed: f64 = desired_speed;` is the name in Python, a name for the setter,
  the type and the name in the simulator. Comments that start with `///` become docstrings.
- In [`lib.rs`](python_bindings_jupedsim/lib.rs), add `mod my_model;` and `my_model::register(m)?;`.
- In [`operational_model_state.rs`](python_bindings_jupedsim/operational_model_state.rs), add
  `MyModel: PyMyModelState,` to the table `built_in_states!`, and `PyMyModelState` to the names after
  `use crate::`.
- In `python_modules/jupedsim/jupedsim`, add both classes wherever you find `SocialForceModel` and
  `SocialForceModelState`: in `__init__.py`, `simulation.py` and the type stubs `pyjupedsim.pyi`.
- Do the same for the lists in `test_stubs.py`, `test_model_defaults.py` and `test_model_properties.py` in
  `python_modules/jupedsim/tests`, so that the tests all models have in common cover yours.

After `maturin develop --release` the model can be used from Python.

### Reading the messages of the compiler

Start with the first error; the others are often consequences. Two that are not about your formulas:

- `no rules expected ...` in `model_state!`: a line does not have the form
  `name: type = default, printed as "name";`. Only the part from the comma to the semicolon may be
  left out.
- `... is not the state of a model known to the simulator`: the line in the table of step 2 is missing.

### Rust for readers of C++ and Python

| Rust | Meaning |
|---|---|
| `state: &MyModelState` | Like `const MyModelState& state` in C++. With `&mut` it can be changed. |
| `AgentStep<'_, MyModelState>` | The step as a model with this state sees it. `'_` says that it is only valid during the call; always write it like that. |
| `Result<Vector>` | A vector or an error. There are no exceptions: a function returns `Ok(vector)` or an error. |
| `something()?` | Takes the value out of a `Result`. If it is an error, the function returns it at this point. |
| `a * b` as the last line, without `;` | The return value. |
| <code>&#124;n&#124; step.no_geometry_between(n)</code> | A lambda function with the argument `n`. |
| `2.0 * distance` | Integers are not converted: `2 * distance` does not compile. |
| `force * 2.0` | Vectors are multiplied with a number on the right. `2.0 * force` does not compile. |
