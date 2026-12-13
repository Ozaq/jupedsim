// SPDX-License-Identifier: LGPL-3.0-or-later
//! What follows a target, by target id. The public transitions, which also carry their source, are
//! defined in Python and passed to the simulation as these.

use pyo3::{exceptions::PyTypeError, prelude::*};
use simulator::{route::TransitionDescription, stage::StageId};

use crate::{
    class::add_class,
    conversion::{Arg, describe},
    errors::call,
};

#[pyclass(
    name = "_FixedTransitionDescription",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
struct PyFixed(TransitionDescription);

#[pymethods]
impl PyFixed {
    #[new]
    #[pyo3(signature = (next, /))]
    fn new(next: Arg<u64>) -> PyResult<Self> {
        call(|| TransitionDescription::fixed(next.0.into())).map(Self)
    }
}

#[pyclass(
    name = "_RoundRobinTransitionDescription",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
struct PyRoundRobin(TransitionDescription);

#[pymethods]
impl PyRoundRobin {
    #[new]
    #[pyo3(signature = (weighted_targets, /))]
    fn new(weighted_targets: Arg<Vec<(u64, u64)>>) -> PyResult<Self> {
        let weighted_stages = weighted_targets.0.into_iter();
        let weighted_stages = weighted_stages.map(|(id, weight)| (StageId::from(id), weight));
        call(|| TransitionDescription::round_robin(weighted_stages.collect())).map(Self)
    }
}

#[pyclass(
    name = "_LeastTargetedTransitionDescription",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
struct PyLeastTargeted(TransitionDescription);

#[pymethods]
impl PyLeastTargeted {
    #[new]
    #[pyo3(signature = (candidates, /))]
    fn new(candidates: Arg<Vec<u64>>) -> PyResult<Self> {
        let candidates = candidates.0.into_iter().map(StageId::from).collect();
        call(|| TransitionDescription::least_targeted(candidates)).map(Self)
    }
}

/// `transition` has to be one of the objects above.
pub fn description(transition: &Bound<'_, PyAny>) -> PyResult<TransitionDescription> {
    if let Ok(fixed) = transition.cast::<PyFixed>() {
        Ok(fixed.get().0.clone())
    } else if let Ok(round_robin) = transition.cast::<PyRoundRobin>() {
        Ok(round_robin.get().0.clone())
    } else if let Ok(least_targeted) = transition.cast::<PyLeastTargeted>() {
        Ok(least_targeted.get().0.clone())
    } else {
        Err(PyTypeError::new_err(format!(
            "expected a transition description, got {}",
            describe(transition)
        )))
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyFixed>(m, &[])?;
    add_class::<PyRoundRobin>(m, &[])?;
    add_class::<PyLeastTargeted>(m, &[])
}
