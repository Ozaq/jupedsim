// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::{
    prelude::*,
    types::{PyDict, PyTuple},
};
use simulator::{
    kernel::Vector,
    operational_models::{
        CollisionFreeSpeedModel, CollisionFreeSpeedModelState, OperationalModelState,
    },
};

use crate::{
    class::add_class, operational_model_state::state_class, python_model::PyOperationalModel,
};

/// Collision Free Speed Model.
///
/// The default collision-free speed model. It is based on the model of Tordeux
/// et al. (2016) (https://arxiv.org/abs/1512.05597, available unchanged as
/// :class:`~jupedsim.CollisionFreeSpeedModelTordeux2016`), with all repulsion
/// parameters per agent instead of global, a vision factor on the neighbor
/// repulsion (``neighbor_repulsion_anisotropy``) and calibrated default
/// parameters.
///
/// The model has no model-level parameters; all parameters are per agent, see
/// :class:`~jupedsim.CollisionFreeSpeedModelState`. The model instance is
/// passed to the simulation:
///
/// .. code:: python
///
///     sim = jupedsim.Simulation(
///         model=jupedsim.CollisionFreeSpeedModel(),
///         geometry=...,
///     )
///     sim.add_agent(
///         region.at(1.0, 1.0),
///         route=route,
///         state=jupedsim.CollisionFreeSpeedModelState(strength_neighbor_repulsion=9.0),
///     )
///
/// .. warning::
///
///     The model instance is consumed by the ``Simulation`` constructor and must
///     not be reused afterwards.
#[pyclass(
    name = "CollisionFreeSpeedModel",
    module = "jupedsim.pyjupedsim",
    extends = PyOperationalModel,
    frozen,
    subclass,
    weakref
)]
pub struct PyCollisionFreeSpeedModel;

#[pymethods]
impl PyCollisionFreeSpeedModel {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs), text_signature = "()")]
    fn new(
        _args: &Bound<'_, PyTuple>,
        _kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyClassInitializer<Self> {
        PyClassInitializer::from(PyOperationalModel::empty("CollisionFreeSpeedModel"))
            .add_subclass(Self)
    }

    fn __init__(slf: &Bound<'_, Self>) -> PyResult<()> {
        slf.as_super().get().set(CollisionFreeSpeedModel::new())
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
    ///     strength_neighbor_repulsion: Strength of the repulsion from neighbors.
    ///     range_neighbor_repulsion: Range of the repulsion from neighbors [m].
    ///     strength_geometry_repulsion: Strength of the repulsion from geometry
    ///         boundaries.
    ///     range_geometry_repulsion: Range of the repulsion from geometry boundaries
    ///         [m].
    ///     neighbor_repulsion_anisotropy: Weight of the vision factor on the
    ///         neighbor repulsion, in [0, 1]. A neighbor counts with the cosine
    ///         of its angle to the desired direction and not at all when it is
    ///         behind (as in the Generalized Centrifugal Force Model). 0 is
    ///         isotropic repulsion, 1 is the full vision factor.
    ///     time_gap: Time constant that describes how fast a pedestrian closes gaps
    ///         [s].
    ///     desired_speed: Maximum (free) walking speed of the agent [m/s].
    ///     radius: Radius of the agent [m].
    "CollisionFreeSpeedModelState" PyCollisionFreeSpeedModelState(CollisionFreeSpeedModelState),
    collision_free_speed, collision_free_speed_mut,
    "(*, orientation=(0.0, 0.0), strength_neighbor_repulsion=3.34, range_neighbor_repulsion=0.129, strength_geometry_repulsion=5.77, range_geometry_repulsion=0.052, neighbor_repulsion_anisotropy=0.5, time_gap=1.01, desired_speed=1.2, radius=0.119)";
    orientation, set_orientation: Vector = orientation;
    strength_neighbor_repulsion, set_strength_neighbor_repulsion: f64 = strength_neighbor_repulsion;
    range_neighbor_repulsion, set_range_neighbor_repulsion: f64 = range_neighbor_repulsion;
    strength_geometry_repulsion, set_strength_geometry_repulsion: f64 = strength_geometry_repulsion;
    range_geometry_repulsion, set_range_geometry_repulsion: f64 = range_geometry_repulsion;
    neighbor_repulsion_anisotropy, set_neighbor_repulsion_anisotropy: f64 = neighbor_repulsion_anisotropy;
    time_gap, set_time_gap: f64 = time_gap;
    desired_speed, set_desired_speed: f64 = v0;
    radius, set_radius: f64 = radius;
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyCollisionFreeSpeedModel>(m, &[])?;
    add_class::<PyCollisionFreeSpeedModelState>(m, PyCollisionFreeSpeedModelState::FIELDS)
}
