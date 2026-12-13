// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::{
    prelude::*,
    types::{PyDict, PyTuple},
};
use simulator::{
    kernel::Vector,
    operational_models::{
        GeneralizedCentrifugalForceModel, GeneralizedCentrifugalForceModelState,
        OperationalModelState,
    },
};

use crate::{
    class::add_class, conversion::argument, operational_model_state::state_class,
    python_model::PyOperationalModel,
};

/// Generalized Centrifugal Force Model.
///
/// See the scientific publication for more details about this model:
/// https://arxiv.org/abs/1008.4297
///
/// The model-level repulsion parameters are carried by the model instance, which
/// is passed to the simulation:
///
/// .. code:: python
///
///     sim = jupedsim.Simulation(
///         model=jupedsim.GeneralizedCentrifugalForceModel(),
///         geometry=...,
///     )
///     sim.add_agent(
///         region.at(1.0, 1.0),
///         route=route,
///         state=jupedsim.GeneralizedCentrifugalForceModelState(desired_speed=1.0),
///     )
///
/// .. warning::
///
///     The model instance is consumed by the ``Simulation`` constructor and must
///     not be reused afterwards.
///
/// Args:
///     strength_neighbor_repulsion: Strength of the repulsion from neighbors.
///     strength_wall_repulsion: Strength of the repulsion from geometry
///         boundaries.
///     max_neighbor_interaction_distance: Cut-off radius for the ped-ped
///         repulsion [m] (r_c in FIG. 7 of the publication).
///     max_geometry_interaction_distance: Cut-off radius for the ped-wall
///         repulsion [m] (r_c in FIG. 7).
///     max_neighbor_interpolation_distance: Distance below which the ped-ped
///         repulsive force is interpolated [m] (r_eps in FIG. 7).
///     max_geometry_interpolation_distance: Distance below which the ped-wall
///         repulsive force is interpolated [m] (r_eps in FIG. 7).
///     max_neighbor_repulsion_force: Maximum ped-ped repulsion force on contact
///         of the ellipses (f_m in FIG. 7).
///     max_geometry_repulsion_force: Maximum ped-wall repulsion force on contact
///         of the ellipses (f_m in FIG. 7).
#[pyclass(
    name = "GeneralizedCentrifugalForceModel",
    module = "jupedsim.pyjupedsim",
    extends = PyOperationalModel,
    frozen,
    subclass,
    weakref
)]
pub struct PyGeneralizedCentrifugalForceModel;

#[pymethods]
impl PyGeneralizedCentrifugalForceModel {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs), text_signature = "(*, strength_neighbor_repulsion=0.3, strength_wall_repulsion=0.2, max_neighbor_interaction_distance=2.0, max_geometry_interaction_distance=2.0, max_neighbor_interpolation_distance=0.1, max_geometry_interpolation_distance=0.1, max_neighbor_repulsion_force=9.0, max_geometry_repulsion_force=3.0)")]
    fn new(
        _args: &Bound<'_, PyTuple>,
        _kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyClassInitializer<Self> {
        PyClassInitializer::from(PyOperationalModel::empty(
            "GeneralizedCentrifugalForceModel",
        ))
        .add_subclass(Self)
    }

    #[pyo3(signature = (*, strength_neighbor_repulsion = 0.3, strength_wall_repulsion = 0.2, max_neighbor_interaction_distance = 2.0, max_geometry_interaction_distance = 2.0, max_neighbor_interpolation_distance = 0.1, max_geometry_interpolation_distance = 0.1, max_neighbor_repulsion_force = 9.0, max_geometry_repulsion_force = 3.0))]
    fn __init__(
        slf: &Bound<'_, Self>,
        #[pyo3(from_py_with = argument)] strength_neighbor_repulsion: f64,
        #[pyo3(from_py_with = argument)] strength_wall_repulsion: f64,
        #[pyo3(from_py_with = argument)] max_neighbor_interaction_distance: f64,
        #[pyo3(from_py_with = argument)] max_geometry_interaction_distance: f64,
        #[pyo3(from_py_with = argument)] max_neighbor_interpolation_distance: f64,
        #[pyo3(from_py_with = argument)] max_geometry_interpolation_distance: f64,
        #[pyo3(from_py_with = argument)] max_neighbor_repulsion_force: f64,
        #[pyo3(from_py_with = argument)] max_geometry_repulsion_force: f64,
    ) -> PyResult<()> {
        slf.as_super()
            .get()
            .set(GeneralizedCentrifugalForceModel::new(
                strength_neighbor_repulsion,
                strength_wall_repulsion,
                max_neighbor_interaction_distance,
                max_geometry_interaction_distance,
                max_neighbor_interpolation_distance,
                max_geometry_interpolation_distance,
                max_neighbor_repulsion_force,
                max_geometry_repulsion_force,
            ))
    }
}

state_class! {
    /// Per-agent state of the Generalized Centrifugal Force Model.
    ///
    /// All arguments are keyword-only with sensible defaults, and every argument is
    /// also a read/write attribute of the same name.
    ///
    /// Args:
    ///     orientation: Unit vector the agent faces. Has to be normalized to length
    ///         1.0.
    ///     speed: Current speed of the agent [m/s].
    ///     desired_direction: Desired direction of the agent (e0).
    ///     orientation_delay: Number of steps since the agent was added; eases the
    ///         initial turn toward the target. Managed by the model, rarely set by
    ///         users.
    ///     mass: Mass of the agent [kg].
    ///     tau: Time constant that describes how fast the agent accelerates to its
    ///         desired speed [s].
    ///     desired_speed: Maximum speed of the agent [m/s] (v0).
    ///     a_v: Stretch of the ellipse semi-axis along the movement vector.
    ///     a_min: Minimum length of the ellipse semi-axis along the movement vector
    ///         [m].
    ///     b_min: Minimum length of the ellipse semi-axis orthogonal to the
    ///         movement vector [m].
    ///     b_max: Maximum length of the ellipse semi-axis orthogonal to the
    ///         movement vector [m].
    "GeneralizedCentrifugalForceModelState" PyGeneralizedCentrifugalForceModelState(GeneralizedCentrifugalForceModelState),
    generalized_centrifugal_force, generalized_centrifugal_force_mut,
    "(*, orientation=(1.0, 0.0), speed=0.0, desired_direction=(0.0, 0.0), orientation_delay=0, mass=1.0, tau=0.5, desired_speed=1.2, a_v=1.0, a_min=0.2, b_min=0.2, b_max=0.4)";
    orientation, set_orientation: Vector = orientation;
    speed, set_speed: f64 = speed;
    desired_direction, set_desired_direction: Vector = e0;
    orientation_delay, set_orientation_delay: i32 = orientation_delay;
    mass, set_mass: f64 = mass;
    tau, set_tau: f64 = tau;
    desired_speed, set_desired_speed: f64 = v0;
    a_v, set_a_v: f64 = av;
    a_min, set_a_min: f64 = a_min;
    b_min, set_b_min: f64 = b_min;
    b_max, set_b_max: f64 = b_max;
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyGeneralizedCentrifugalForceModel>(m, &[])?;
    add_class::<PyGeneralizedCentrifugalForceModelState>(
        m,
        PyGeneralizedCentrifugalForceModelState::FIELDS,
    )
}
