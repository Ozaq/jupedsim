// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::{
    prelude::*,
    types::{PyDict, PyTuple},
};
use simulator::{
    kernel::Vector,
    operational_models::{
        OperationalModelState, WarpDriverModel, WarpDriverModelState, WarpDriverParameters,
    },
};

use crate::{
    class::add_class, conversion::argument, errors::call, operational_model_state::state_class,
    python_model::PyOperationalModel,
};

/// WarpDriver Model.
///
/// Based on Wolinski, Lin, and Pettré (2016) -- probabilistic collision
/// avoidance using warped intrinsic fields.
///
/// The model-level parameters (the precomputed intrinsic collision-probability
/// field controlled by ``sigma``, the sampling and look-ahead parameters and the
/// ``rng_seed`` each agent's random numbers derive from) are carried by the
/// model instance, which is passed to the simulation:
///
/// .. code:: python
///
///     sim = jupedsim.Simulation(
///         model=jupedsim.WarpDriverModel(sigma=0.3, rng_seed=42),
///         geometry=...,
///     )
///     sim.add_agent(
///         region.at(1.0, 1.0),
///         route=route,
///         state=jupedsim.WarpDriverModelState(),
///     )
///
/// .. warning::
///
///     The model instance is consumed by the ``Simulation`` constructor and must
///     not be reused afterwards.
///
/// Args:
///     sigma: Gaussian spread of the intrinsic field. Larger values create
///         smoother, wider collision zones.
///     time_horizon: Look-ahead time for collision prediction [s]. Larger values
///         detect collisions earlier but increase computation.
///     step_size: Gradient descent step size (alpha). Controls how aggressively
///         agents deviate from their projected trajectory.
///     time_uncertainty: Time uncertainty parameter (lambda). Spreads the
///         collision field along the time axis, so collisions further in the
///         future are treated as less certain.
///     velocity_uncertainty_x: Longitudinal velocity uncertainty. Compresses the
///         collision field along the direction of motion.
///     velocity_uncertainty_y: Lateral velocity uncertainty. Expands the
///         collision field perpendicular to the direction of motion.
///     num_samples: Number of evenly spaced sample points on the projected
///         trajectory.
///     rng_seed: Seed of the per-agent random numbers used for symmetry-breaking
///         perturbations and detour side selection. A fixed seed gives
///         reproducible runs.
#[pyclass(
    name = "WarpDriverModel",
    module = "jupedsim.pyjupedsim",
    extends = PyOperationalModel,
    frozen,
    subclass,
    weakref
)]
pub struct PyWarpDriverModel;

#[pymethods]
impl PyWarpDriverModel {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs), text_signature = "(*, sigma=0.3, time_horizon=2.0, step_size=0.5, time_uncertainty=0.5, velocity_uncertainty_x=0.2, velocity_uncertainty_y=0.2, num_samples=20, rng_seed=42)")]
    fn new(
        _args: &Bound<'_, PyTuple>,
        _kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyClassInitializer<Self> {
        PyClassInitializer::from(PyOperationalModel::empty("WarpDriverModel")).add_subclass(Self)
    }

    #[pyo3(signature = (*, sigma = 0.3, time_horizon = 2.0, step_size = 0.5, time_uncertainty = 0.5, velocity_uncertainty_x = 0.2, velocity_uncertainty_y = 0.2, num_samples = 20, rng_seed = 42))]
    fn __init__(
        slf: &Bound<'_, Self>,
        #[pyo3(from_py_with = argument)] sigma: f64,
        #[pyo3(from_py_with = argument)] time_horizon: f64,
        #[pyo3(from_py_with = argument)] step_size: f64,
        #[pyo3(from_py_with = argument)] time_uncertainty: f64,
        #[pyo3(from_py_with = argument)] velocity_uncertainty_x: f64,
        #[pyo3(from_py_with = argument)] velocity_uncertainty_y: f64,
        #[pyo3(from_py_with = argument)] num_samples: i32,
        #[pyo3(from_py_with = argument)] rng_seed: u64,
    ) -> PyResult<()> {
        let parameters = WarpDriverParameters {
            sigma,
            time_horizon,
            step_size,
            time_uncertainty,
            velocity_uncertainty_x,
            velocity_uncertainty_y,
            num_samples,
            rng_seed,
        };
        slf.as_super()
            .get()
            .set(call(|| WarpDriverModel::new(parameters))?)
    }
}

state_class! {
    /// Per-agent state of the WarpDriver Model.
    ///
    /// All arguments are keyword-only with sensible defaults, and every argument is
    /// also a read/write attribute of the same name. The bookkeeping of the stuck
    /// detection (``stuck_time``, ``displacement_x``, ``displacement_y``,
    /// ``detour_time`` and ``detour_side``) is managed by the model and rarely set
    /// by users.
    ///
    /// Args:
    ///     orientation: Unit vector the agent faces.
    ///     radius: Physical radius of the agent [m]. Used in the Minkowski sum for
    ///         collision detection and in the short-range repulsion.
    ///     desired_speed: Free-flow speed the agent tries to maintain [m/s].
    ///     stuck_time: Time the agent has stayed within the stuck radius of its
    ///         anchor position [s].
    ///     displacement_x: Net displacement from the anchor position along x [m].
    ///     displacement_y: Net displacement from the anchor position along y [m].
    ///     detour_time: Remaining duration of the current detour [s]; zero when
    ///         the agent is not detouring.
    ///     detour_side: Side of the lateral detour, ``1`` or ``-1``.
    "WarpDriverModelState" PyWarpDriverModelState(WarpDriverModelState),
    warp_driver, warp_driver_mut,
    "(*, orientation=(0.0, 0.0), radius=0.15, desired_speed=1.2, stuck_time=0.0, displacement_x=0.0, displacement_y=0.0, detour_time=0.0, detour_side=1)";
    orientation, set_orientation: Vector = orientation;
    radius, set_radius: f64 = radius;
    desired_speed, set_desired_speed: f64 = v0;
    stuck_time, set_stuck_time: f64 = stuck_time;
    displacement_x, set_displacement_x: f64 = displacement_x;
    displacement_y, set_displacement_y: f64 = displacement_y;
    detour_time, set_detour_time: f64 = detour_time;
    detour_side, set_detour_side: i32 = detour_side;
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyWarpDriverModel>(m, &[])?;
    add_class::<PyWarpDriverModelState>(m, PyWarpDriverModelState::FIELDS)
}
