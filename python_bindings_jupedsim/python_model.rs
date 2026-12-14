// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    fmt::{self, Display, Formatter},
    sync::{Arc, OnceLock, Weak},
};

use pyo3::{
    exceptions::{PyTypeError, PyValueError},
    intern,
    prelude::*,
    types::PyTuple,
};
use simulator::{
    Error,
    agent_view::{AgentStep, AgentView},
    generic_agent::GenericAgent,
    kernel::Vector,
    operational_models::{
        AgentState, CustomModelState, ModelState, OperationalModel, OperationalModelState,
        OperationalModelType,
    },
};

use crate::{
    agent_view::{PyAgentStep, PyAgentView},
    callback_views::Callback,
    class::{add_class, new_like},
    conversion::{Arg, Load, Numbers, describe, xy},
    errors::{call, from_exception, invalid_type, invalid_value},
    late::Late,
    operational_model_state::{custom_state, own_state_to_python, python_state},
    shared_simulation::SharedSimulation,
    turns::{run_python, run_python_if_attached},
};

/// The state of an agent of a model written in Python: any object. Copies share it.
pub struct PythonState(pub Py<PyAny>);

impl Drop for PythonState {
    /// Dropping the last reference may run code of the user, e.g. `__del__`.
    fn drop(&mut self) {
        run_python_if_attached(|py| drop(std::mem::replace(&mut self.0, py.None())));
    }
}

impl Display for PythonState {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.write_str("PythonState")
    }
}

/// How a model written in Python finds the simulation it runs in, which it needs to make views. The
/// simulation owns the model, so the model is told only afterwards.
#[derive(Clone, Default)]
pub struct SimulationLink(Arc<OnceLock<Weak<SharedSimulation>>>);

impl SimulationLink {
    /// Once, right after `simulation` was created.
    pub fn set(&self, simulation: &Arc<SharedSimulation>) {
        let _ = self.0.set(Arc::downgrade(simulation));
    }

    fn get(&self) -> Weak<SharedSimulation> {
        self.0.get().cloned().unwrap_or_default()
    }
}

/// A `jupedsim.CustomOperationalModel`, for the simulator.
pub struct PythonModel {
    model: Py<PyAny>,
    simulation: SimulationLink,
}

impl Drop for PythonModel {
    /// Like [`PythonState`], when the simulation is closed.
    fn drop(&mut self) {
        run_python_if_attached(|py| drop(std::mem::replace(&mut self.model, py.None())));
    }
}

impl PythonModel {
    /// The model of a fork, which `simulation` will lead to, whose agents are `agents`. The model and
    /// the states of the agents may refer to each other, so `copy` gets all of them at once, as
    /// `(model, states)`, and returns their copies in the same way.
    pub fn fork_with(
        &self,
        agents: &mut [GenericAgent],
        copy: &Bound<'_, PyAny>,
        simulation: &SimulationLink,
    ) -> PyResult<Self> {
        let states = agents.iter().map(|agent| python_state(&agent.state));
        let states: Vec<&Py<PyAny>> = states
            .map(|state| state.map(|state| &state.0))
            .collect::<PyResult<_>>()?;
        let (model, states): (Py<PyAny>, Vec<Py<PyAny>>) =
            run_python(|_| copy.call1(((&self.model, states),))?.extract())?;
        for (agent, state) in agents.iter_mut().zip(states) {
            agent.state = custom_state(state);
        }
        Ok(Self {
            model,
            simulation: simulation.clone(),
        })
    }
}

// Not a `Model`, which can always be cloned: a copy needs to know the simulation it belongs to.
impl OperationalModel for PythonModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::CustomModel
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> simulator::Result<Vector> {
        let current = CustomModelState::of(current)?.get::<PythonState>()?;
        let callback = Callback::new(self.simulation.get(), step.agent().clone(), step.dt);
        let (state, movement) = run_python(|py| {
            compute_next_state(self.model.bind(py), current, PyAgentView::new(&callback))
        })
        .map_err(from_exception)?;
        *next = CustomModelState::new(state).into();
        Ok(movement)
    }

    fn check_model_constraint(
        &self,
        agent: &GenericAgent,
        view: &AgentView<'_>,
    ) -> simulator::Result<()> {
        let state = CustomModelState::of(&agent.state)?.get::<PythonState>()?;
        let callback = Callback::new(self.simulation.get(), view.agent().clone(), f64::NAN);
        let _end = callback.end_on_exit();
        run_python(|py| {
            let view = Bound::new(py, PyAgentView::new(&callback))?;
            let name = intern!(py, "check_model_constraint");
            self.model.bind(py).call_method1(name, (&state.0, view))?;
            Ok(())
        })
        .map_err(from_exception)
    }

    fn seed_agent_state(&mut self, state: &mut OperationalModelState) -> simulator::Result<()> {
        let state = CustomModelState::of_mut(state)?;
        let seeded = run_python(|py| {
            seed_agent_state(self.model.bind(py), state.get::<PythonState>()?)
                .map_err(from_exception)
        })?;
        state.set(seeded)
    }

    /// Python runs one thread at a time anyway, and users expect their model to be called on the
    /// thread of `iterate()`, for one agent after the other.
    fn supports_parallel_step(&self) -> bool {
        false
    }
}

/// One step of `model`, which is written in Python, for an agent with the state `current` that sees
/// `view`. The view it is called with ends with the call, also when that raises.
fn compute_next_state(
    model: &Bound<'_, PyAny>,
    current: &PythonState,
    view: PyAgentView,
) -> PyResult<(PythonState, Vector)> {
    let py = model.py();
    let _end = view.callback().end_on_exit();
    let step = Bound::new(py, PyAgentStep::of(view.clone()))?;
    let update = model.call_method1(intern!(py, "compute_next_state"), (&current.0, step))?;

    let Ok(update) = update.cast::<PyTuple>() else {
        return Err(invalid_type(format!(
            "compute_next_state() must return a (state, movement) pair, got {}",
            describe(&update)
        )));
    };
    if update.len() != 2 {
        return Err(invalid_type(format!(
            "compute_next_state() must return a (state, movement) pair, got {} values",
            update.len()
        )));
    }
    let (next, movement) = (update.get_item(0)?, update.get_item(1)?);
    // States are shared, not copied, so a model that changes the one it was given and returns it
    // would change what the other agents see.
    if next.is(&current.0) {
        return Err(invalid_value(
            "Current and updated model state are the same instance. compute_next_state() must \
             return a new state object, e.g. dataclasses.replace(state, ...).",
        ));
    }
    let Some(Numbers([x, y])) = Load::load(&movement)? else {
        return Err(invalid_type(format!(
            "Movement returned by compute_next_state() is of wrong type: expected \
             tuple[float, float], got {}",
            describe(&movement)
        )));
    };
    let movement = Vector::new(x, y);
    if !x.is_finite() || !y.is_finite() {
        return Err(invalid_value(format!(
            "Movement returned by compute_next_state() must be finite, got {movement}"
        )));
    }
    Ok((PythonState(next.unbind()), movement))
}

fn seed_agent_state(model: &Bound<'_, PyAny>, state: &PythonState) -> PyResult<PythonState> {
    let py = model.py();
    let seeded = model.call_method1(intern!(py, "seed_agent_state"), (&state.0,))?;
    // Catches a forgotten return (None) and handing back the delegated state instead of the agent's
    // own.
    let state_type = state.0.bind(py).get_type();
    if !seeded.is_instance(&state_type)? {
        return Err(invalid_type(format!(
            "seed_agent_state() must return a state of type {}, got {}",
            state_type.name()?,
            describe(&seeded)
        )));
    }
    Ok(PythonState(seeded.unbind()))
}

// The state of an agent of a model written in Python, where the simulator expects one.
#[pyclass(
    name = "_CustomModelState",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyCustomModelState(pub Py<PyAny>);

#[pymethods]
impl PyCustomModelState {
    #[new]
    #[pyo3(signature = (model, /))]
    fn new(model: Py<PyAny>) -> Self {
        Self(model)
    }

    #[getter]
    fn model(&self, py: Python<'_>) -> Py<PyAny> {
        self.0.clone_ref(py)
    }
}

enum HeldModel {
    BuiltIn(Box<dyn OperationalModel>),
    Python(Py<PyAny>),
    /// Given to a simulation.
    Consumed,
}

/// Base of all built-in operational models.
///
/// Every operational model is passed to a :class:`~jupedsim.Simulation` as a
/// configured instance carrying its model-level parameters, e.g.
/// :class:`~jupedsim.SocialForceModel`,
/// :class:`~jupedsim.CollisionFreeSpeedModelTordeux2016` or
/// :class:`~jupedsim.WarpDriverModel`. Custom Python models are passed as
/// instances of a :class:`~jupedsim.CustomOperationalModel` subclass.
#[pyclass(
    name = "OperationalModel",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyOperationalModel(Late<HeldModel>);

impl PyOperationalModel {
    /// For `__new__` of the built-in model `class`. Its `__init__` calls [`Self::set`].
    pub fn empty(class: &'static str) -> Self {
        Self(Late::empty(class))
    }

    pub fn set(&self, model: impl OperationalModel + 'static) -> PyResult<()> {
        self.0.set(HeldModel::BuiltIn(Box::new(model)))
    }

    /// Moves the model out, for the simulation that `simulation` will lead to.
    pub fn take(&self, simulation: &SimulationLink) -> PyResult<Box<dyn OperationalModel>> {
        self.0
            .write(|slot| match std::mem::replace(slot, HeldModel::Consumed) {
                HeldModel::BuiltIn(model) => Ok(model),
                HeldModel::Python(model) => Ok(Box::new(PythonModel {
                    model,
                    simulation: simulation.clone(),
                })),
                HeldModel::Consumed => Err(consumed()),
            })
    }
}

fn consumed() -> PyErr {
    PyValueError::new_err(
        "This model was already passed to a Simulation, which consumed it. Create a new one.",
    )
}

/// A model that delegates hands on the step it was given (or one derived from it).
fn as_agent_step<'a>(step: &'a Bound<'_, PyAny>) -> PyResult<&'a PyAgentView> {
    let Ok(step) = step.cast::<PyAgentStep>() else {
        return Err(invalid_type(format!(
            "compute_next_state() expects the step it was called with, got {}",
            describe(step)
        )));
    };
    let view = step.as_super().get();
    view.callback().check("AgentStep")?;
    Ok(view)
}

fn check_type(
    model: OperationalModelType,
    state: &OperationalModelState,
    verb: &str,
) -> PyResult<()> {
    if state.model_type() != model {
        return Err(invalid_type(format!(
            "{model} cannot {verb} a state of type '{}'",
            state.model_type()
        )));
    }
    Ok(())
}

#[pymethods]
impl PyOperationalModel {
    // For a custom model that delegates to this one: a fork of its simulation needs a copy that hands
    // out the same streams of random numbers.
    fn __deepcopy__<'py>(
        slf: &Bound<'py, Self>,
        memo: &Bound<'py, PyAny>,
    ) -> PyResult<Bound<'py, Self>> {
        let model = slf.get().0.read(|model| match model {
            HeldModel::BuiltIn(model) => Ok(HeldModel::BuiltIn(call(|| model.fork())?)),
            HeldModel::Python(_) => Err(PyTypeError::new_err("cannot copy a _PythonModel")),
            HeldModel::Consumed => Ok(HeldModel::Consumed),
        })?;
        let copy = new_like(slf, memo)?;
        copy.get().0.set(model)?;
        Ok(copy)
    }

    /// Run this model for one step.
    ///
    /// Lets a custom model delegate to a built-in one. The agent's stored
    /// state is not touched.
    ///
    /// Args:
    ///     state: Model state of this model's type to advance.
    ///     step: The :class:`~jupedsim.AgentStep` the custom model was
    ///         called with, optionally mapped with
    ///         :meth:`~jupedsim.AgentStep.with_neighbor_state_mapping`.
    ///
    /// Returns:
    ///     A pair ``(next_state, movement)``; ``movement`` is the offset
    ///     ``(dx, dy)`` the agent wants to move by.
    ///
    /// Raises:
    ///     SimulationError: If ``state`` is not of this model's type,
    ///         ``step`` is not an :class:`~jupedsim.AgentStep`, a
    ///         neighbor carries a state this model cannot read, or
    ///         ``state`` draws random numbers and was never passed
    ///         through :meth:`seed_state`.
    fn compute_next_state<'py>(
        &self,
        py: Python<'py>,
        state: Arg<OperationalModelState>,
        step: &Bound<'py, PyAny>,
    ) -> PyResult<(Bound<'py, PyAny>, (f64, f64))> {
        let current = state.0;
        let python_model = self.0.read(|model| {
            let model = match model {
                HeldModel::BuiltIn(model) => model,
                // Not called from here: it may get back to this object and consume it.
                HeldModel::Python(model) => return Ok(Err(model.clone_ref(py))),
                HeldModel::Consumed => return Err(consumed()),
            };
            let view = as_agent_step(step)?;
            let model_type = model.model_type();
            check_type(model_type, &current, "compute")?;
            let mut next = current.clone();
            let movement = view.callback().with_step(view.mapper(), |step| {
                let result = model.compute_next_state(&current, &mut next, step);
                result.map_err(|error| match error {
                    // The state handed in is of the right type, so it was a neighbor's.
                    Error::WrongStateType if step.has_neighbor_mapping() => {
                        Error::InvalidType(format!(
                            "{model_type} encountered a neighbor it cannot read. The mapping \
                             passed to with_neighbor_state_mapping() has to return \
                             '{model_type}' states."
                        ))
                    }
                    Error::WrongStateType => Error::InvalidType(format!(
                        "{model_type} encountered a neighbor it cannot read. Map neighbors to \
                         '{model_type}' states with AgentStep.with_neighbor_state_mapping() \
                         before delegating."
                    )),
                    other => other,
                })
            })?;
            Ok(Ok((next, movement)))
        })?;
        let (next, movement) = match python_model {
            Ok(result) => result,
            Err(model) => {
                let view = as_agent_step(step)?;
                check_type(OperationalModelType::CustomModel, &current, "compute")?;
                let current = python_state(&current)?;
                let (next, movement) = compute_next_state(model.bind(py), current, view.nested())?;
                (CustomModelState::new(next).into(), movement)
            }
        };
        Ok((own_state_to_python(py, next)?, xy(movement)))
    }

    /// Give a new agent's state its random number stream.
    ///
    /// Lets a custom model delegating to a built-in one seed the states
    /// it delegates, from
    /// :meth:`~jupedsim.CustomOperationalModel.seed_agent_state`. Every
    /// call hands out the next stream of the sequence the model's seed
    /// starts, so call it exactly once per agent, in the order the
    /// agents are added. Models that draw no random numbers return the
    /// state unchanged.
    ///
    /// Args:
    ///     state: Model state of this model's type to seed.
    ///
    /// Returns:
    ///     A seeded copy of ``state``.
    ///
    /// Raises:
    ///     SimulationError: If ``state`` is not of this model's type.
    fn seed_state<'py>(
        &self,
        py: Python<'py>,
        state: Arg<OperationalModelState>,
    ) -> PyResult<Bound<'py, PyAny>> {
        let mut state = state.0;
        let python_model = self.0.write(|model| match model {
            HeldModel::BuiltIn(model) => {
                check_type(model.model_type(), &state, "seed")?;
                call(|| model.seed_agent_state(&mut state))?;
                Ok(None)
            }
            HeldModel::Python(model) => Ok(Some(model.clone_ref(py))),
            HeldModel::Consumed => Err(consumed()),
        })?;
        if let Some(model) = python_model {
            check_type(OperationalModelType::CustomModel, &state, "seed")?;
            let seeded = seed_agent_state(model.bind(py), python_state(&state)?)?;
            state = CustomModelState::new(seeded).into();
        }
        own_state_to_python(py, state)
    }
}

#[pyclass(
    name = "_PythonModel",
    module = "jupedsim.pyjupedsim",
    extends = PyOperationalModel,
    frozen,
    subclass,
    weakref
)]
pub struct PyPythonModel;

#[pymethods]
impl PyPythonModel {
    #[new]
    fn new(model: Bound<'_, PyAny>) -> PyResult<PyClassInitializer<Self>> {
        let py = model.py();
        let is_model = [
            intern!(py, "compute_next_state"),
            intern!(py, "check_model_constraint"),
            intern!(py, "seed_agent_state"),
        ]
        .into_iter()
        .all(|method| model.hasattr(method).unwrap_or(false));
        if !is_model {
            return Err(PyValueError::new_err(
                "_PythonModel requires a CustomOperationalModel instance",
            ));
        }
        let base = PyOperationalModel(Late::of("_PythonModel", HeldModel::Python(model.unbind())));
        Ok(PyClassInitializer::from(base).add_subclass(Self))
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyCustomModelState>(m, &[])?;
    add_class::<PyOperationalModel>(m, &[])?;
    add_class::<PyPythonModel>(m, &[])
}
