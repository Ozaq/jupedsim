// SPDX-License-Identifier: LGPL-3.0-or-later
//! The states of the agents as Python objects.

use pyo3::prelude::*;
use simulator::{
    generic_agent::AgentId,
    kernel::Vector,
    operational_models::{CustomModelState, OperationalModelState},
};

use crate::{
    anticipation_velocity_model::PyAnticipationVelocityModelState,
    collision_free_speed_model::PyCollisionFreeSpeedModelState,
    collision_free_speed_model_tordeux2016::PyCollisionFreeSpeedModelTordeux2016State,
    conversion::{Load, xy},
    errors::{call, to_exception},
    generalized_centrifugal_force_model::PyGeneralizedCentrifugalForceModelState,
    late::Late,
    motivation_collision_free_speed_model::PyMotivationCollisionFreeSpeedModelState,
    python_model::{PyCustomModelState, PythonState},
    simulation::PySimulation,
    social_force_model::PySocialForceModelState,
    warp_driver_model::PyWarpDriverModelState,
};

/// The state of one of the built-in models.
pub trait BuiltInState: Clone + Into<OperationalModelState> {
    fn of(state: &OperationalModelState) -> simulator::Result<&Self>;
    fn of_mut(state: &mut OperationalModelState) -> simulator::Result<&mut Self>;
}

/// What an object of a state class refers to.
enum Place<S> {
    /// A state of its own.
    Here(S),
    /// The state of an agent. It is looked up in every access, as the agent may be gone.
    Agent(Py<PySimulation>, AgentId),
}

pub struct StateCell<S>(Late<Place<S>>);

impl<S: BuiltInState> StateCell<S> {
    pub fn empty(class: &'static str) -> Self {
        Self(Late::empty(class))
    }

    pub fn of(class: &'static str, state: S) -> Self {
        Self(Late::of(class, Place::Here(state)))
    }

    pub fn of_agent(
        class: &'static str,
        simulation: &Bound<'_, PySimulation>,
        agent: AgentId,
    ) -> Self {
        let simulation = simulation.clone().unbind();
        Self(Late::of(class, Place::Agent(simulation, agent)))
    }

    pub fn set(&self, state: S) -> PyResult<()> {
        self.0.set(Place::Here(state))
    }

    pub fn read<R>(&self, f: impl FnOnce(&S) -> R) -> PyResult<R> {
        self.0.read(|place| match place {
            Place::Here(state) => Ok(f(state)),
            Place::Agent(simulation, id) => call(|| {
                let agent = simulation.get().core().agent_again(*id)?;
                Ok(f(S::of(&agent.state)?))
            }),
        })
    }

    pub fn write(&self, f: impl FnOnce(&mut S)) -> PyResult<()> {
        self.0.write(|place| match place {
            Place::Here(state) => {
                f(state);
                Ok(())
            }
            Place::Agent(simulation, id) => call(|| {
                let mut agent = simulation.get().core().agent_again_mut(*id)?;
                f(S::of_mut(&mut agent.state)?);
                Ok(())
            }),
        })
    }
}

/// What a state consists of.
pub trait Field: Load + Copy {
    type Python;

    fn to_python(self) -> Self::Python;
}

impl Field for f64 {
    type Python = Self;

    fn to_python(self) -> Self {
        self
    }
}

impl Field for i32 {
    type Python = Self;

    fn to_python(self) -> Self {
        self
    }
}

impl Field for Vector {
    type Python = (f64, f64);

    fn to_python(self) -> (f64, f64) {
        xy(self)
    }
}

/// Defines the Python class of the state of a built-in model.
///
/// Every field is listed with the name it has in Python, the name of its setter, its type and its name
/// in the simulator. Further methods follow a `+`. The default values are those of the simulator; the signature repeats them for
/// `help()`.
macro_rules! state_class {
    (
        $(#[$attribute:meta])*
        $name:literal $class:ident($state:ty), $get:ident, $get_mut:ident, $signature:literal;
        $($python:ident, $set:ident: $type:ty = $field:ident;)*
        $(+ { $($extra:tt)* })?
    ) => {
        $(#[$attribute])*
        #[pyclass(
            name = $name,
            module = "jupedsim.pyjupedsim",
            frozen,
            subclass,
            weakref
        )]
        pub struct $class(pub $crate::operational_model_state::StateCell<$state>);

        impl $class {
            pub const NAME: &'static str = $name;
            pub const FIELDS: &'static [&'static str] = &[$(stringify!($python)),*];
        }

        impl $crate::operational_model_state::BuiltInState for $state {
            fn of(state: &OperationalModelState) -> ::simulator::Result<&Self> {
                state.$get()
            }

            fn of_mut(state: &mut OperationalModelState) -> ::simulator::Result<&mut Self> {
                state.$get_mut()
            }
        }

        #[pymethods]
        impl $class {
            #[new]
            #[pyo3(signature = (*_args, **_kwargs), text_signature = $signature)]
            fn new(_args: &Bound<'_, PyTuple>, _kwargs: Option<&Bound<'_, PyDict>>) -> Self {
                Self($crate::operational_model_state::StateCell::empty($name))
            }

            #[pyo3(signature = (*, $($python = <$state>::default().$field),*))]
            fn __init__(
                &self,
                $(#[pyo3(from_py_with = $crate::conversion::argument)] $python: $type,)*
            ) -> PyResult<()> {
                let mut state = <$state>::default();
                $(state.$field = $python;)*
                self.0.set(state)
            }

            $(
                #[getter]
                fn $python(
                    &self,
                ) -> PyResult<<$type as $crate::operational_model_state::Field>::Python> {
                    self.0.read(|state| {
                        $crate::operational_model_state::Field::to_python(state.$field)
                    })
                }

                #[setter]
                fn $set(&self, value: $crate::conversion::Arg<$type>) -> PyResult<()> {
                    self.0.write(|state| state.$field = value.0)
                }
            )*

            $($($extra)*)?
        }
    };
}
pub(crate) use state_class;

/// What has to be done for every state class.
macro_rules! built_in_states {
    ($($variant:ident: $class:ident,)*) => {
        impl Load for OperationalModelState {
            fn expected() -> String {
                "the state of a model".to_owned()
            }

            fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
                $(
                    if let Ok(state) = object.cast::<$class>() {
                        return state.get().0.read(|state| state.clone().into()).map(Some);
                    }
                )*
                let custom = object.cast::<PyCustomModelState>();
                Ok(custom
                    .ok()
                    .map(|state| custom_state(state.get().0.clone_ref(object.py()))))
            }
        }

        /// `state` as an object of its own. A custom state is wrapped.
        pub fn own_state_to_python(
            py: Python<'_>,
            state: OperationalModelState,
        ) -> PyResult<Bound<'_, PyAny>> {
            match state {
                $(OperationalModelState::$variant(state) => {
                    let state = StateCell::of($class::NAME, state);
                    Ok(Bound::new(py, $class(state))?.into_any())
                })*
                OperationalModelState::Custom(state) => {
                    let state = python_state_of(&state)?.0.clone_ref(py);
                    Ok(Bound::new(py, PyCustomModelState(state))?.into_any())
                }
            }
        }

        /// The state of the agent `id`. Changing it changes the agent.
        pub fn state_of_agent<'py>(
            simulation: &Bound<'py, PySimulation>,
            id: AgentId,
        ) -> PyResult<Bound<'py, PyAny>> {
            let py = simulation.py();
            call(|| {
                let agent = simulation.get().core().agent_again(id)?;
                Ok(match &agent.state {
                    $(OperationalModelState::$variant(_) => {
                        let state = StateCell::of_agent($class::NAME, simulation, id);
                        Bound::new(py, $class(state)).map(Bound::into_any)
                    })*
                    OperationalModelState::Custom(state) => {
                        let state = state.get::<PythonState>()?.0.clone_ref(py);
                        Bound::new(py, PyCustomModelState(state)).map(Bound::into_any)
                    }
                })
            })?
        }
    };
}

built_in_states! {
    GeneralizedCentrifugalForce: PyGeneralizedCentrifugalForceModelState,
    CollisionFreeSpeedTordeux2016: PyCollisionFreeSpeedModelTordeux2016State,
    CollisionFreeSpeed: PyCollisionFreeSpeedModelState,
    MotivationCollisionFreeSpeed: PyMotivationCollisionFreeSpeedModelState,
    AnticipationVelocity: PyAnticipationVelocityModelState,
    SocialForce: PySocialForceModelState,
    WarpDriver: PyWarpDriverModelState,
}

/// Any object as the state of an agent of a model written in Python.
pub fn custom_state(state: Py<PyAny>) -> OperationalModelState {
    CustomModelState::new(PythonState(state)).into()
}

fn python_state_of(state: &CustomModelState) -> PyResult<&PythonState> {
    state.get().map_err(to_exception)
}

/// The opposite of [`custom_state`].
pub fn python_state(state: &OperationalModelState) -> PyResult<&PythonState> {
    python_state_of(state.custom().map_err(to_exception)?)
}

/// A model state as user code sees it: a copy of a built-in state, or the very object that a model
/// written in Python returned.
pub fn state_to_python<'py>(
    py: Python<'py>,
    state: &OperationalModelState,
) -> PyResult<Bound<'py, PyAny>> {
    match state {
        OperationalModelState::Custom(state) => Ok(python_state_of(state)?.0.bind(py).clone()),
        state => own_state_to_python(py, state.clone()),
    }
}
