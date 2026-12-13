// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::{
    prelude::*,
    types::{PyDict, PyTuple},
};
use simulator::{
    kernel::Vector,
    operational_models::{OperationalModelState, SocialForceModel, SocialForceModelState},
};

use crate::{
    class::add_class,
    conversion::{argument, xy},
    operational_model_state::state_class,
    python_model::PyOperationalModel,
};

/// Social Force Model.
///
/// See the scientific publication for more details about this model:
/// https://doi.org/10.1038/35035023
///
/// The model-level parameters (``body_force`` and ``friction``) are carried by
/// the model instance, which is passed to the simulation:
///
/// .. code:: python
///
///     sim = jupedsim.Simulation(
///         model=jupedsim.SocialForceModel(
///             body_force=120000, friction=240000
///         ),
///         geometry=...,
///     )
///     sim.add_agent(
///         region.at(1.0, 1.0),
///         route=route,
///         state=jupedsim.SocialForceModelState(mass=75.0),
///     )
///
/// .. warning::
///
///     The model instance is consumed by the ``Simulation`` constructor and must
///     not be reused afterwards.
///
/// Args:
///     body_force: Strength with which an agent is influenced by pushing forces
///         from obstacles and neighbors in its direct proximity [kg s^-2] (k).
///     friction: Strength with which an agent is influenced by frictional forces
///         from obstacles and neighbors in its direct proximity [kg m^-1 s^-1]
///         (kappa).
#[pyclass(
    name = "SocialForceModel",
    module = "jupedsim.pyjupedsim",
    extends = PyOperationalModel,
    frozen,
    subclass,
    weakref
)]
pub struct PySocialForceModel;

#[pymethods]
impl PySocialForceModel {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs), text_signature = "(*, body_force=120000.0, friction=240000.0)")]
    fn new(
        _args: &Bound<'_, PyTuple>,
        _kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyClassInitializer<Self> {
        PyClassInitializer::from(PyOperationalModel::empty("SocialForceModel")).add_subclass(Self)
    }

    #[pyo3(signature = (*, body_force = 120000.0, friction = 240000.0))]
    fn __init__(
        slf: &Bound<'_, Self>,
        #[pyo3(from_py_with = argument)] body_force: f64,
        #[pyo3(from_py_with = argument)] friction: f64,
    ) -> PyResult<()> {
        slf.as_super()
            .get()
            .set(SocialForceModel::new(body_force, friction))
    }
}

state_class! {
    /// Per-agent state of the Social Force Model.
    ///
    /// All arguments are keyword-only with sensible defaults, and every argument is
    /// also a read/write attribute of the same name.
    ///
    /// Args:
    ///     velocity: Current velocity of the agent [m/s].
    ///     mass: Mass of the agent [kg] (m).
    ///     desired_speed: Desired speed of the agent [m/s] (v0).
    ///     reaction_time: Reaction time of the agent [s] (tau).
    ///     agent_scale: How strongly the agent is influenced by pushing forces from
    ///         neighbors [N] (A).
    ///     obstacle_scale: How strongly the agent is influenced by pushing forces
    ///         from obstacles [N] (A).
    ///     force_distance: How much the distance between the agent and obstacles or
    ///         neighbors influences the social forces [m] (B).
    ///     radius: Radius of the space the agent occupies [m] (r).
    ///
    /// The read-only attribute ``orientation`` is the normalized ``velocity``.
    "SocialForceModelState" PySocialForceModelState(SocialForceModelState),
    social_force, social_force_mut,
    "(*, velocity=(0.0, 0.0), mass=80.0, desired_speed=0.8, reaction_time=0.5, agent_scale=2000.0, obstacle_scale=2000.0, force_distance=0.08, radius=0.3)";
    velocity, set_velocity: Vector = velocity;
    mass, set_mass: f64 = mass;
    desired_speed, set_desired_speed: f64 = desired_speed;
    reaction_time, set_reaction_time: f64 = reaction_time;
    agent_scale, set_agent_scale: f64 = agent_scale;
    obstacle_scale, set_obstacle_scale: f64 = obstacle_scale;
    force_distance, set_force_distance: f64 = force_distance;
    radius, set_radius: f64 = radius;
    + {
        #[getter]
        fn orientation(&self) -> PyResult<(f64, f64)> {
            self.0.read(|state| xy(state.velocity.normalized()))
        }
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PySocialForceModel>(m, &[])?;
    add_class::<PySocialForceModelState>(m, PySocialForceModelState::FIELDS)
}
