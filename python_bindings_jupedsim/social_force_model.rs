// SPDX-License-Identifier: LGPL-3.0-or-later

// The classes `SocialForceModel` and `SocialForceModelState` of the Python package. "How to add an
// operational model" in CONTRIBUTING.md says to start from a copy of this file, so comments like this
// one explain what to change in it. Those with three slashes are the docstrings.

use pyo3::{
    prelude::*,
    types::{PyDict, PyTuple},
};
use simulator::{
    kernel::Vector,
    operational_models::{SocialForceModel, SocialForceModelState},
};

use crate::{
    class::add_class,
    conversion::{argument, xy},
    operational_model_state::state_class,
    python_model::PyOperationalModel,
};

// 1. The class of the model. Its docstring explains the parameters that all agents share.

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
    // Takes any arguments and does nothing with them, because classes that users derive from this one may
    // take others. All there is to change is `text_signature`, which `help()` shows.
    #[new]
    #[pyo3(signature = (*_args, **_kwargs), text_signature = "(*, body_force=120000.0, friction=240000.0)")]
    fn new(
        _args: &Bound<'_, PyTuple>,
        _kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyClassInitializer<Self> {
        PyClassInitializer::from(PyOperationalModel::empty("SocialForceModel")).add_subclass(Self)
    }

    // Here the arguments count: every parameter with its default value, and once more with its type. For a
    // model without parameters, see `collision_free_speed_model.rs`.
    #[pyo3(signature = (*, body_force = 120000.0, friction = 240000.0))]
    fn __init__(
        slf: &Bound<'_, Self>,
        #[pyo3(from_py_with = argument)] body_force: f64,
        #[pyo3(from_py_with = argument)] friction: f64,
    ) -> PyResult<()> {
        // What is in `set(...)` creates the model of the simulator. If its `new` can fail, see
        // `warp_driver_model.rs`.
        slf.as_super()
            .get()
            .set(SocialForceModel::new(body_force, friction))
    }
}

// 2. The class of the state. The macro writes it: a constructor, an attribute for every field, and
// copying. It gets the docstring, the name in Python, the name in Rust, the state in the simulator, and
// what `help()` shows as the signature.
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
    "(*, velocity=(0.0, 0.0), mass=80.0, desired_speed=0.8, reaction_time=0.5, agent_scale=2000.0, obstacle_scale=2000.0, force_distance=0.08, radius=0.3)";
    // A line per field: its name in Python, a name for the function that sets it, its type, and its
    // name in the simulator. The default values are those of the simulator.
    velocity, set_velocity: Vector = velocity;
    mass, set_mass: f64 = mass;
    desired_speed, set_desired_speed: f64 = desired_speed;
    reaction_time, set_reaction_time: f64 = reaction_time;
    agent_scale, set_agent_scale: f64 = agent_scale;
    obstacle_scale, set_obstacle_scale: f64 = obstacle_scale;
    force_distance, set_force_distance: f64 = force_distance;
    radius, set_radius: f64 = radius;
    // Whatever else the class can do. If there is nothing, leave out the whole block, and `xy` in
    // `use crate::` above.
    + {
        #[getter]
        fn orientation(&self) -> PyResult<(f64, f64)> {
            self.0.read(|state| xy(state.velocity.normalized()))
        }
    }
}

// 3. Adds both classes to the module. `lib.rs` calls this.
pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PySocialForceModel>(m, &[])?;
    add_class::<PySocialForceModelState>(m, PySocialForceModelState::FIELDS)
}
