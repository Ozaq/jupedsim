// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::{
    prelude::*,
    types::{PyDict, PyTuple},
};
use simulator::{
    kernel::Vector,
    operational_models::{
        AnticipationVelocityModel, AnticipationVelocityModelState, OperationalModelState,
    },
};

use crate::{
    class::add_class, conversion::argument, operational_model_state::state_class,
    python_model::PyOperationalModel,
};

/// Anticipation Velocity Model (AVM).
///
/// The AVM incorporates pedestrian anticipation, divided into three phases:
/// perception of the current situation, prediction of future situations and
/// strategy selection leading to action. A general description of the AVM can be
/// found in the originating publication
/// https://doi.org/10.1016/j.trc.2021.103464
///
/// The model-level parameters (``pushout_strength`` and ``rng_seed``) are carried
/// by the model instance, which is passed to the simulation:
///
/// .. code:: python
///
///     sim = jupedsim.Simulation(
///         model=jupedsim.AnticipationVelocityModel(rng_seed=1234),
///         geometry=...,
///     )
///     sim.add_agent(
///         region.at(1.0, 1.0),
///         route=route,
///         state=jupedsim.AnticipationVelocityModelState(),
///     )
///
/// .. warning::
///
///     The model instance is consumed by the ``Simulation`` constructor and must
///     not be reused afterwards.
///
/// Args:
///     pushout_strength: Scale of the outward component added to an agent's
///         movement while it is within the critical wall distance. Combined with
///         the parallel component of the agent's direction this keeps agents at
///         a safe distance from walls and yields smooth gliding along them.
///     rng_seed: Seed of the per-agent random numbers.
#[pyclass(
    name = "AnticipationVelocityModel",
    module = "jupedsim.pyjupedsim",
    extends = PyOperationalModel,
    frozen,
    subclass,
    weakref
)]
pub struct PyAnticipationVelocityModel;

#[pymethods]
impl PyAnticipationVelocityModel {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs), text_signature = "(*, pushout_strength=0.3, rng_seed=42)")]
    fn new(
        _args: &Bound<'_, PyTuple>,
        _kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyClassInitializer<Self> {
        PyClassInitializer::from(PyOperationalModel::empty("AnticipationVelocityModel"))
            .add_subclass(Self)
    }

    #[pyo3(signature = (*, pushout_strength = 0.3, rng_seed = 42))]
    fn __init__(
        slf: &Bound<'_, Self>,
        #[pyo3(from_py_with = argument)] pushout_strength: f64,
        #[pyo3(from_py_with = argument)] rng_seed: u64,
    ) -> PyResult<()> {
        slf.as_super()
            .get()
            .set(AnticipationVelocityModel::new(pushout_strength, rng_seed))
    }
}

state_class! {
    /// Per-agent state of the Anticipation Velocity Model.
    ///
    /// All arguments are keyword-only with sensible defaults, and every argument is
    /// also a read/write attribute of the same name.
    ///
    /// Args:
    ///     orientation: Unit vector the agent faces.
    ///     strength_neighbor_repulsion: Strength of the repulsion from neighbors.
    ///     range_neighbor_repulsion: Range of the repulsion from neighbors [m].
    ///     wall_buffer_distance: Buffer distance the agent keeps to walls [m].
    ///     anticipation_time: Time span over which the agent anticipates the
    ///         movement of its neighbors [s].
    ///     reaction_time: Time the agent needs to change its direction [s].
    ///     velocity: Current velocity of the agent [m/s].
    ///     time_gap: Time constant that describes how fast a pedestrian closes gaps
    ///         [s].
    ///     desired_speed: Maximum (free) walking speed of the agent [m/s].
    ///     radius: Radius of the agent [m].
    "AnticipationVelocityModelState" PyAnticipationVelocityModelState(AnticipationVelocityModelState),
    anticipation_velocity, anticipation_velocity_mut,
    "(*, orientation=(0.0, 0.0), strength_neighbor_repulsion=8.0, range_neighbor_repulsion=0.1, wall_buffer_distance=0.1, anticipation_time=1.0, reaction_time=0.3, velocity=(0.0, 0.0), time_gap=1.06, desired_speed=1.2, radius=0.2)";
    orientation, set_orientation: Vector = orientation;
    strength_neighbor_repulsion, set_strength_neighbor_repulsion: f64 = strength_neighbor_repulsion;
    range_neighbor_repulsion, set_range_neighbor_repulsion: f64 = range_neighbor_repulsion;
    wall_buffer_distance, set_wall_buffer_distance: f64 = wall_buffer_distance;
    anticipation_time, set_anticipation_time: f64 = anticipation_time;
    reaction_time, set_reaction_time: f64 = reaction_time;
    velocity, set_velocity: Vector = velocity;
    time_gap, set_time_gap: f64 = time_gap;
    desired_speed, set_desired_speed: f64 = v0;
    radius, set_radius: f64 = radius;
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyAnticipationVelocityModel>(m, &[])?;
    add_class::<PyAnticipationVelocityModelState>(m, PyAnticipationVelocityModelState::FIELDS)
}
