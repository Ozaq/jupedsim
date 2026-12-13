// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::{
    prelude::*,
    types::{PyDict, PyTuple},
};
use simulator::{
    kernel::Vector,
    operational_models::{
        MotivationCollisionFreeSpeedModel, MotivationCollisionFreeSpeedModelState,
        OperationalModelState,
    },
};

use crate::{
    class::add_class, operational_model_state::state_class, python_model::PyOperationalModel,
};

/// Motivation Collision Free Speed Model as published by Üsten et al. (2026)
/// (https://arxiv.org/abs/2604.26858).
///
/// Variant of the Collision Free Speed Model with anisotropic neighbor
/// interaction and relaxed heading dynamics. The walking direction is obtained
/// by rotating a reference direction (the desired direction bent by wall
/// repulsion) away from the most relevant forward neighbor, while the walking
/// speed follows from a scalar spacing via the optimal-velocity relation. The
/// heading angle is relaxed in time to suppress jitter.
///
/// The model has no model-level parameters; all parameters are per agent, see
/// :class:`~jupedsim.MotivationCollisionFreeSpeedModelState`. The model instance is
/// passed to the simulation:
///
/// .. code:: python
///
///     sim = jupedsim.Simulation(
///         model=jupedsim.MotivationCollisionFreeSpeedModel(),
///         geometry=...,
///     )
///     sim.add_agent(
///         region.at(1.0, 1.0),
///         route=route,
///         state=jupedsim.MotivationCollisionFreeSpeedModelState(desired_speed=1.4),
///     )
///
/// .. warning::
///
///     The model instance is consumed by the ``Simulation`` constructor and must
///     not be reused afterwards.
#[pyclass(
    name = "MotivationCollisionFreeSpeedModel",
    module = "jupedsim.pyjupedsim",
    extends = PyOperationalModel,
    frozen,
    subclass,
    weakref
)]
pub struct PyMotivationCollisionFreeSpeedModel;

#[pymethods]
impl PyMotivationCollisionFreeSpeedModel {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs), text_signature = "()")]
    fn new(
        _args: &Bound<'_, PyTuple>,
        _kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyClassInitializer<Self> {
        PyClassInitializer::from(PyOperationalModel::empty(
            "MotivationCollisionFreeSpeedModel",
        ))
        .add_subclass(Self)
    }

    fn __init__(slf: &Bound<'_, Self>) -> PyResult<()> {
        slf.as_super()
            .get()
            .set(MotivationCollisionFreeSpeedModel::new())
    }
}

state_class! {
    /// Per-agent state of the Motivation Collision Free Speed Model.
    ///
    /// All arguments are keyword-only with sensible defaults, and every argument is
    /// also a read/write attribute of the same name.
    ///
    /// Args:
    ///     orientation: Unit vector the agent faces.
    ///     strength_neighbor_repulsion: Maximum turning angle [rad], clamped against
    ///         ``theta_max_upper_bound``.
    ///     range_neighbor_repulsion: Base perception range [m]; combined with the
    ///         scale factors below to form the anisotropic decay lengths
    ///         ``r_x = range_neighbor_repulsion * range_x_scale`` and
    ///         ``r_y = range_neighbor_repulsion * range_y_scale``.
    ///     strength_geometry_repulsion: Strength of the wall repulsion that bends the
    ///         reference direction.
    ///     range_geometry_repulsion: Decay length of the wall repulsion [m].
    ///     range_x_scale: Longitudinal aspect factor of the perception field.
    ///     range_y_scale: Lateral aspect factor of the perception field.
    ///     theta_max_upper_bound: Hard upper bound on the per-step turning angle
    ///         [rad].
    ///     agent_buffer: Buffer distance subtracted from the spacing in the
    ///         optimal-velocity relation [m]; shifts the speed-zero point to a
    ///         positive spacing.
    ///     time_gap: Time gap in the optimal-velocity relation [s].
    ///     desired_speed: Maximum (free) walking speed of the agent [m/s].
    ///     radius: Radius of the agent [m].
    ///     heading_angle: Persistent heading used by the temporal relaxation [rad].
    ///         Managed by the model, rarely set by users.
    "MotivationCollisionFreeSpeedModelState" PyMotivationCollisionFreeSpeedModelState(MotivationCollisionFreeSpeedModelState),
    motivation_collision_free_speed, motivation_collision_free_speed_mut,
    "(*, orientation=(1.0, 0.0), strength_neighbor_repulsion=8.0, range_neighbor_repulsion=0.1, strength_geometry_repulsion=5.0, range_geometry_repulsion=0.02, range_x_scale=20.0, range_y_scale=8.0, theta_max_upper_bound=1.57, agent_buffer=0.0, time_gap=1.0, desired_speed=1.2, radius=0.2, heading_angle=0.0)";
    orientation, set_orientation: Vector = orientation;
    strength_neighbor_repulsion, set_strength_neighbor_repulsion: f64 = strength_neighbor_repulsion;
    range_neighbor_repulsion, set_range_neighbor_repulsion: f64 = range_neighbor_repulsion;
    strength_geometry_repulsion, set_strength_geometry_repulsion: f64 = strength_geometry_repulsion;
    range_geometry_repulsion, set_range_geometry_repulsion: f64 = range_geometry_repulsion;
    range_x_scale, set_range_x_scale: f64 = range_x_scale;
    range_y_scale, set_range_y_scale: f64 = range_y_scale;
    theta_max_upper_bound, set_theta_max_upper_bound: f64 = theta_max_upper_bound;
    agent_buffer, set_agent_buffer: f64 = agent_buffer;
    time_gap, set_time_gap: f64 = time_gap;
    desired_speed, set_desired_speed: f64 = v0;
    radius, set_radius: f64 = radius;
    heading_angle, set_heading_angle: f64 = heading_angle;
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyMotivationCollisionFreeSpeedModel>(m, &[])?;
    add_class::<PyMotivationCollisionFreeSpeedModelState>(
        m,
        PyMotivationCollisionFreeSpeedModelState::FIELDS,
    )
}
