// SPDX-License-Identifier: LGPL-3.0-or-later

use std::sync::Arc;

use pyo3::prelude::*;
use simulator::{
    agent_view::{NeighborStateMapper, WallView},
    geometry::Location,
    kernel::Vector,
    operational_models::OperationalModelState,
};

use crate::{
    callback_views::{Callback, PythonNeighborStateMapper},
    class::add_class,
    conversion::{Arg, Callable, argument, point_xy, repr, xy},
    operational_model_state::state_to_python,
};

/// A neighboring agent as seen from the agent that asked for it.
///
/// Obtained from :meth:`~jupedsim.AgentView.other_agents_in_range`. Only valid for the
/// duration of the callback it was created in; never store it: reading
/// :attr:`state` after the callback has returned raises
/// :class:`~jupedsim.SimulationError`.
#[pyclass(
    name = "NeighborView",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyNeighborView {
    callback: Arc<Callback>,
    relative_position: Vector,
    /// As seen by the one who asked, i.e. mapped if there is a mapping.
    state: OperationalModelState,
    location: Location,
}

#[pymethods]
impl PyNeighborView {
    /// Vector from the querying agent to this neighbor.
    #[getter]
    fn relative_position(&self) -> (f64, f64) {
        xy(self.relative_position)
    }

    /// Model state of this neighbor.
    ///
    /// Treat it as read-only: state may only be changed by returning a new
    /// state object from ``compute_next_state``.
    #[getter]
    fn state<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        self.callback.check("NeighborView")?;
        state_to_python(py, &self.state)
    }

    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        let relative_position = repr(xy(self.relative_position), py)?;
        Ok(format!(
            "NeighborView(relative_position={relative_position})"
        ))
    }
}

/// A wall segment as seen from the agent that asked for it.
///
/// Obtained from :meth:`~jupedsim.AgentView.walls_in_range`. The view is always
/// relative to the agent - as if the agent sits at the origin.
#[pyclass(
    name = "WallView",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyWallView(WallView);

#[pymethods]
impl PyWallView {
    /// The part of the segment within the queried distance, relative to the agent.
    #[getter]
    fn segment(&self) -> ((f64, f64), (f64, f64)) {
        (point_xy(self.0.segment.p1), point_xy(self.0.segment.p2))
    }

    /// The point on the segment closest to the agent.
    #[getter]
    fn closest_point(&self) -> (f64, f64) {
        point_xy(self.0.closest_point)
    }

    /// Distance to that point.
    #[getter]
    fn distance(&self) -> f64 {
        self.0.distance
    }

    /// Unit vector pointing from the wall towards the agent.
    ///
    /// This is the direction a repulsion acts in. It is ``(0.0, 0.0)`` for an
    /// agent standing exactly on the wall, where no direction exists.
    #[getter]
    fn normal(&self) -> (f64, f64) {
        xy(self.0.normal)
    }

    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        Ok(format!(
            "WallView(distance={}, normal={})",
            repr(self.0.distance, py)?,
            repr(xy(self.0.normal), py)?
        ))
    }
}

/// What an agent perceives of its surroundings, relative to where it stands.
///
/// Passed to
/// :meth:`~jupedsim.CustomOperationalModel.check_model_constraint`
/// and, as :class:`~jupedsim.AgentStep`, to
/// :meth:`~jupedsim.CustomOperationalModel.compute_next_state`.
/// Do not store instances beyond the callback they were created in:
/// accessing a view after its callback has returned raises
/// :class:`~jupedsim.SimulationError`.
///
/// Example:
///     Visibility-filtered neighborhood::
///
///         def compute_next_state(self, state, step):
///             boundaries = step.walls_in_range(1.0)
///             neighbors = step.other_agents_in_range(
///                 5.0,
///                 lambda n: step.no_geometry_between(n),
///             )
#[pyclass(
    name = "AgentView",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
#[derive(Clone)]
pub struct PyAgentView {
    callback: Arc<Callback>,
    /// `None` if neighbors are seen with their own state.
    mapper: Option<Arc<PythonNeighborStateMapper>>,
}

impl PyAgentView {
    pub fn new(callback: &Arc<Callback>) -> Self {
        Self {
            callback: callback.clone(),
            mapper: None,
        }
    }

    pub fn callback(&self) -> &Callback {
        &self.callback
    }

    pub fn mapper(&self) -> Option<&dyn NeighborStateMapper> {
        self.mapper.as_deref().map(|mapper| mapper as _)
    }

    /// This view for a model that is delegated to, with a lifetime of its own.
    pub fn nested(&self) -> Self {
        Self {
            callback: self.callback.nested(),
            mapper: self.mapper.clone(),
        }
    }

    fn mapped(&self, repack: Callable) -> Self {
        Self {
            callback: self.callback.clone(),
            mapper: Some(Arc::new(PythonNeighborStateMapper(repack.0))),
        }
    }
}

#[pymethods]
impl PyAgentView {
    /// Return agents within *radius*, excluding the agent itself.
    ///
    /// Args:
    ///     radius: Search radius.
    ///     predicate: Optional callable ``(neighbor) -> bool``. Only neighbors
    ///         for which the predicate returns a true value are included. Use
    ///         :meth:`no_geometry_between` to filter by line-of-sight, or
    ///         compose multiple predicates with ``lambda n: p1(n) and p2(n)``.
    ///
    /// Returns:
    ///     List of :class:`~jupedsim.NeighborView`. Only valid during the
    ///     current callback.
    #[pyo3(signature = (radius, predicate = None))]
    fn other_agents_in_range<'py>(
        &self,
        py: Python<'py>,
        radius: Arg<f64>,
        predicate: Option<Arg<Callable>>,
    ) -> PyResult<Vec<Bound<'py, PyNeighborView>>> {
        self.callback.check("AgentView")?;
        // The surroundings are not looked at any more when Python code runs, which may do anything.
        let neighbors = self.callback.with_step(None, |view| {
            let neighbors = view.other_agents_in_range(radius.0)?.into_iter();
            Ok(neighbors
                .map(|neighbor| PyNeighborView {
                    callback: self.callback.clone(),
                    relative_position: neighbor.relative_position,
                    state: (*neighbor.state).clone(),
                    location: *neighbor.location(),
                })
                .collect::<Vec<_>>())
        })?;
        let neighbors = neighbors.into_iter().map(|mut neighbor| {
            if let Some(mapper) = &self.mapper {
                neighbor.state = mapper.map(py, &neighbor.state)?;
            }
            Ok(neighbor)
        });
        // All neighbors are mapped before the predicate sees the first one.
        let neighbors = neighbors.collect::<PyResult<Vec<_>>>()?;
        let mut accepted = Vec::with_capacity(neighbors.len());
        for neighbor in neighbors {
            let neighbor = Bound::new(py, neighbor)?;
            let accept = match &predicate {
                Some(Arg(Callable(predicate))) => {
                    predicate.bind(py).call1((&neighbor,))?.is_truthy()?
                }
                None => true,
            };
            if accept {
                accepted.push(neighbor);
            }
        }
        Ok(accepted)
    }

    /// Return ``True`` when nothing blocks the straight line to *target*.
    ///
    /// Given a :class:`~jupedsim.NeighborView`, this answers whether that
    /// neighbor can be seen. Given an offset, it answers whether the straight
    /// line to that point is free of geometry — which is also whether the agent
    /// can move there, as what blocks the line of sight blocks the step.
    ///
    /// Args:
    ///     target: A :class:`~jupedsim.NeighborView`, or an offset from the
    ///         agent as ``(dx, dy)``.
    ///
    /// Returns:
    ///     ``True`` if no geometry intersects the line to *target*.
    fn no_geometry_between(&self, target: &Bound<'_, PyAny>) -> PyResult<bool> {
        if let Ok(neighbor) = target.cast::<PyNeighborView>() {
            self.callback.check("AgentView")?;
            let neighbor = neighbor.get();
            neighbor.callback.check("NeighborView")?;
            return self
                .callback
                .with_step(None, |view| view.can_see(&neighbor.location));
        }
        let offset: Vector = argument(target)?;
        self.callback.check("AgentView")?;
        self.callback
            .with_step(None, |view| view.no_geometry_along(offset))
    }

    /// Return the walls within *distance* of the agent.
    ///
    /// Args:
    ///     distance: Maximum distance.
    ///
    /// Returns:
    ///     List of :class:`~jupedsim.WallView`, each as seen from the agent.
    fn walls_in_range(&self, distance: Arg<f64>) -> PyResult<Vec<PyWallView>> {
        self.callback.check("AgentView")?;
        self.callback.with_step(None, |view| {
            Ok(view.walls_in_range(distance.0)?.map(PyWallView).collect())
        })
    }

    /// Return this view with every neighbor seen through *repack*.
    ///
    /// Use this to delegate a view to a built-in model whose
    /// ``check_model_constraint`` expects neighbors to carry its own state type::
    ///
    ///     def check_model_constraint(self, state, view):
    ///         cfsm_view = view.with_neighbor_state_mapping(self.as_cfsm_state)
    ///         return self._cfsm.check_model_constraint(state.sub, cfsm_view)
    ///
    /// This view is not modified, so the model keeps seeing its own states.
    ///
    /// Args:
    ///     repack: Callable ``(neighbor_state) -> state``, called once per
    ///         neighbor per query. It has to return a built-in model state.
    ///
    /// Returns:
    ///     A new :class:`~jupedsim.AgentView`. Only valid during the current
    ///     callback.
    fn with_neighbor_state_mapping(&self, repack: Arg<Callable>) -> PyResult<Self> {
        self.callback.check("AgentView")?;
        Ok(self.mapped(repack.0))
    }
}

/// An :class:`~jupedsim.AgentView` plus what only holds for one step.
///
/// Passed to
/// :meth:`~jupedsim.CustomOperationalModel.compute_next_state`.
/// Accessing a step after its callback has returned raises
/// :class:`~jupedsim.SimulationError`.
#[pyclass(
    name = "AgentStep",
    module = "jupedsim.pyjupedsim",
    extends = PyAgentView,
    frozen,
    subclass,
    weakref
)]
pub struct PyAgentStep;

impl PyAgentStep {
    pub fn of(view: PyAgentView) -> PyClassInitializer<Self> {
        PyClassInitializer::from(view).add_subclass(Self)
    }
}

#[pymethods]
impl PyAgentStep {
    /// Return this step with every neighbor seen through *repack*.
    ///
    /// Use this to delegate a step to a built-in model whose
    /// ``compute_next_state`` expects neighbors to carry its own state type::
    ///
    ///     def compute_next_state(self, state, step):
    ///         cfsm_step = step.with_neighbor_state_mapping(self.as_cfsm_state)
    ///         sub, movement = self._cfsm.compute_next_state(state.sub, cfsm_step)
    ///         return replace(state, sub=sub), movement
    ///
    /// This step is not modified, so the model keeps seeing its own states.
    ///
    /// Args:
    ///     repack: Callable ``(neighbor_state) -> state``, called once per
    ///         neighbor per query. It has to return a built-in model state.
    ///
    /// Returns:
    ///     A new :class:`~jupedsim.AgentStep`. Only valid during the current
    ///     callback.
    fn with_neighbor_state_mapping<'py>(
        slf: &Bound<'py, Self>,
        repack: Arg<Callable>,
    ) -> PyResult<Bound<'py, Self>> {
        let view = slf.as_super().get();
        view.callback.check("AgentStep")?;
        Bound::new(slf.py(), Self::of(view.mapped(repack.0)))
    }

    /// Duration of this simulation step in seconds.
    #[getter]
    fn dt(slf: &Bound<'_, Self>) -> PyResult<f64> {
        let callback = slf.as_super().get().callback();
        callback.check("AgentStep")?;
        Ok(callback.dt())
    }

    /// Unit vector along the route to the agent's final target.
    ///
    /// Zero when the agent has already reached it.
    #[getter]
    fn route_orientation(slf: &Bound<'_, Self>) -> PyResult<(f64, f64)> {
        let callback = slf.as_super().get().callback();
        callback.check("AgentStep")?;
        Ok(xy(callback.agent().route_orientation))
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyNeighborView>(m, &[])?;
    add_class::<PyWallView>(m, &[])?;
    add_class::<PyAgentView>(m, &[])?;
    add_class::<PyAgentStep>(m, &[])
}
