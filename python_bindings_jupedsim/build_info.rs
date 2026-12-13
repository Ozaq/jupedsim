// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::prelude::*;

use crate::class::add_class;

// Written by build.rs.
const GIT_COMMIT_HASH: &str = env!("JUPEDSIM_GIT_COMMIT_HASH");
const GIT_COMMIT_DATE: &str = env!("JUPEDSIM_GIT_COMMIT_DATE");
const GIT_BRANCH: &str = env!("JUPEDSIM_GIT_BRANCH");
const COMPILER: &str = "rustc";
const COMPILER_VERSION: &str = env!("JUPEDSIM_COMPILER_VERSION");
const LIBRARY_VERSION: &str = env!("CARGO_PKG_VERSION");

/// Build information about this jupedsim module.
///
/// Printable, see :func:`get_build_info`.
#[pyclass(
    name = "BuildInfo",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
struct PyBuildInfo;

#[pymethods]
impl PyBuildInfo {
    #[new]
    fn new() -> Self {
        Self
    }

    /// SHA1 commit hash this module was built from.
    #[getter]
    fn git_commit_hash(&self) -> &'static str {
        GIT_COMMIT_HASH
    }

    /// Date of the commit this module was built from.
    #[getter]
    fn git_commit_date(&self) -> &'static str {
        GIT_COMMIT_DATE
    }

    /// Git branch this module was built from.
    #[getter]
    fn git_branch(&self) -> &'static str {
        GIT_BRANCH
    }

    /// Compiler the native code was compiled with.
    #[getter]
    fn compiler(&self) -> &'static str {
        COMPILER
    }

    /// Version of the compiler the native code was compiled with.
    #[getter]
    fn compiler_version(&self) -> &'static str {
        COMPILER_VERSION
    }

    /// Version of the jupedsim library, e.g. ``2.0.0``.
    #[getter]
    fn library_version(&self) -> &'static str {
        LIBRARY_VERSION
    }

    fn __repr__(&self) -> String {
        format!(
            "JuPedSim {LIBRARY_VERSION}:\n--------------------------------\n\
             Commit: {GIT_COMMIT_HASH} from {GIT_BRANCH} on {GIT_COMMIT_DATE}\n\
             Compiler: {COMPILER} ({COMPILER_VERSION})"
        )
    }
}

/// Get build information about jupedsim.
///
/// The received :class:`BuildInfo` is printable, e.g.
///
/// .. code:: python
///
///     print(get_build_info())
///
/// This will display a human-readable string stating
/// basic information about this library.
///
/// Returns:
///     Build information of this module.
#[pyfunction]
fn get_build_info() -> PyBuildInfo {
    PyBuildInfo
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyBuildInfo>(m, &[])?;
    m.add_function(wrap_pyfunction!(get_build_info, m)?)
}
