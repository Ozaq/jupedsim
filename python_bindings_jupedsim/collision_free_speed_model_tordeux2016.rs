// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::{
    prelude::*,
    types::{PyDict, PyTuple},
};
use simulator::{
    kernel::Vector,
    operational_models::{
        CollisionFreeSpeedModelTordeux2016, CollisionFreeSpeedModelTordeux2016State,
        OperationalModelState,
    },
};

use crate::{
    class::add_class, conversion::argument, operational_model_state::state_class,
    python_model::PyOperationalModel,
};

/// Collision Free Speed Model as published by Tordeux et al. (2016).
///
/// This model is kept as published, so that results stay reproducible against
/// the paper. For new simulations use :class:`~jupedsim.CollisionFreeSpeedModel`.
///
/// A general description of the Collision Free Speed Model can be found in the
/// originating publication https://arxiv.org/abs/1512.05597. A more detailed
/// description can be found at
/// https://pedestriandynamics.org/models/collision_free_speed_model/
///
/// The model-level repulsion parameters are carried by the model instance, which
/// is passed to the simulation:
///
/// .. code:: python
///
///     sim = jupedsim.Simulation(
///         model=jupedsim.CollisionFreeSpeedModelTordeux2016(),
///         geometry=...,
///     )
///     sim.add_agent(
///         region.at(1.0, 1.0),
///         route=route,
///         state=jupedsim.CollisionFreeSpeedModelTordeux2016State(desired_speed=1.4),
///     )
///
/// .. warning::
///
///     The model instance is consumed by the ``Simulation`` constructor and must
///     not be reused afterwards.
///
/// Args:
///     strength_neighbor_repulsion: Strength of the repulsion from neighbors.
///     range_neighbor_repulsion: Range of the repulsion from neighbors [m].
///     strength_geometry_repulsion: Strength of the repulsion from geometry
///         boundaries.
///     range_geometry_repulsion: Range of the repulsion from geometry boundaries
///         [m].
#[pyclass(
    name = "CollisionFreeSpeedModelTordeux2016",
    module = "jupedsim.pyjupedsim",
    extends = PyOperationalModel,
    frozen,
    subclass,
    weakref
)]
pub struct PyCollisionFreeSpeedModelTordeux2016;

#[pymethods]
impl PyCollisionFreeSpeedModelTordeux2016 {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs), text_signature = "(*, strength_neighbor_repulsion=8.0, range_neighbor_repulsion=0.1, strength_geometry_repulsion=5.0, range_geometry_repulsion=0.02)")]
    fn new(
        _args: &Bound<'_, PyTuple>,
        _kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyClassInitializer<Self> {
        PyClassInitializer::from(PyOperationalModel::empty(
            "CollisionFreeSpeedModelTordeux2016",
        ))
        .add_subclass(Self)
    }

    #[pyo3(signature = (*, strength_neighbor_repulsion = 8.0, range_neighbor_repulsion = 0.1, strength_geometry_repulsion = 5.0, range_geometry_repulsion = 0.02))]
    fn __init__(
        slf: &Bound<'_, Self>,
        #[pyo3(from_py_with = argument)] strength_neighbor_repulsion: f64,
        #[pyo3(from_py_with = argument)] range_neighbor_repulsion: f64,
        #[pyo3(from_py_with = argument)] strength_geometry_repulsion: f64,
        #[pyo3(from_py_with = argument)] range_geometry_repulsion: f64,
    ) -> PyResult<()> {
        slf.as_super()
            .get()
            .set(CollisionFreeSpeedModelTordeux2016::new(
                strength_neighbor_repulsion,
                range_neighbor_repulsion,
                strength_geometry_repulsion,
                range_geometry_repulsion,
            ))
    }
}

state_class! {
    /// Per-agent state of the Collision Free Speed Model.
    ///
    /// All arguments are keyword-only with sensible defaults, and every argument is
    /// also a read/write attribute of the same name.
    ///
    /// Args:
    ///     orientation: Unit vector the agent faces.
    ///     time_gap: Time constant that describes how fast a pedestrian closes gaps
    ///         [s].
    ///     desired_speed: Maximum (free) walking speed of the agent [m/s].
    ///     radius: Radius of the agent [m].
    "CollisionFreeSpeedModelTordeux2016State" PyCollisionFreeSpeedModelTordeux2016State(CollisionFreeSpeedModelTordeux2016State),
    collision_free_speed_tordeux2016, collision_free_speed_tordeux2016_mut,
    "(*, orientation=(0.0, 0.0), time_gap=1.0, desired_speed=1.2, radius=0.2)";
    orientation, set_orientation: Vector = orientation;
    time_gap, set_time_gap: f64 = time_gap;
    desired_speed, set_desired_speed: f64 = v0;
    radius, set_radius: f64 = radius;
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyCollisionFreeSpeedModelTordeux2016>(m, &[])?;
    add_class::<PyCollisionFreeSpeedModelTordeux2016State>(
        m,
        PyCollisionFreeSpeedModelTordeux2016State::FIELDS,
    )
}
