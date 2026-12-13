[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.1293771.svg)](https://doi.org/10.5281/zenodo.1293771)
[![GitHub license](https://img.shields.io/badge/license-LGPL-blue.svg)](https://raw.githubusercontent.com/PedestrianDynamics/jupedsim/master/LICENSE)
![PyPI - Python Version](https://img.shields.io/pypi/pyversions/jupedsim)
![PyPI - Version](https://img.shields.io/pypi/v/jupedsim)

# Jülich Pedestrian Simulator - JuPedSim

JuPedSim is a library to simulate pedestrian dynamics. This software was
initiated at the Institute for Civil Safety
[IAS-7](https://www.fz-juelich.de/en/ias/ias-7) of the Jülich Research Center
(Forschungszentrum Jülich GmbH) in Germany and continues to evolve with support and
contributions from a diverse and engaged community.

We are grateful to all the contributors who have helped shape JuPedSim into what
it is today.

You can find the full list of contributors [here](CONTRIBUTORS.md).

**AI Usage Disclosure**: We use AI coding agents in the development of JuPedSim.
Commits generated partially or fully by coding agents are annotated.

## Quick User Guide

### Installation

It is easiest to install directly with pip from
[PyPI](https://pypi.org/project/jupedsim/):

```
pip install jupedsim
```

### Usage

Please consult our [documentation](http://jupedsim.org).

## Contributing

JuPedSim is licensed under [GNU LGPLv3](LICENSE). We are open to
contributions. Read [how to contribute](CONTRIBUTING.md).


### Questions

If you have a question or a problem, please open a new topic in
[GitHub discussions](https://github.com/PedestrianDynamics/jupedsim/discussions).

## License

[GNU LGPLv3](LICENSE)

## Building from source

The core is written in Rust. Only a small part that wraps
[CGAL](https://www.cgal.org) is C++, and Cargo compiles it. You need

- a Rust toolchain (`rustc` and `cargo`, >= 1.88),
- a C++20 compiler (clang, GCC or MSVC),
- Python 3.12 to 3.14.

CMake is not needed. The CGAL headers are a git submodule, so fetch it first:

```bash
git clone --recurse-submodules https://github.com/PedestrianDynamics/jupedsim.git
cd jupedsim
# or, in an existing clone: git submodule update --init
```

### Install

```bash
pip install .
```

### Develop

Create and activate a virtual environment, then install the Python
dependencies and build the package into it. [maturin](https://www.maturin.rs)
is part of `requirements.txt`.

```bash
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
maturin develop --release
```

`maturin develop` installs `jupedsim` in editable mode. Python files are used
from the source tree; after a change to Rust or C++ code, run it again. Without
`--release` the build is unoptimized and slow.

Run the tests:

```bash
cargo test --release --workspace
PYTHONPATH=python_modules/jupedsim_examples pytest python_modules/jupedsim/tests python_modules/jupedsim_examples/tests
```

> [!TIP]
> Enable automatic recursion into submodules for this repo by calling:
>
> ```bash
> git config submodule.recurse true
> ```

> [!NOTE]
> JuPedSim does not build against Python 3.13.4 on Windows.
