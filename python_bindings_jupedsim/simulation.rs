// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    any::Any,
    collections::BTreeMap,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use numpy::{PyArray1, PyArray2, PyReadonlyArray2};
use pyo3::{
    exceptions::{PyTypeError, PyValueError},
    intern,
    prelude::*,
};
use simulator::{
    geometry::{Location, RegionId},
    id_and_name::id_and_name,
    operational_models::{OperationalModelState, OperationalModelType},
    polygon::{PolyWithHoles, Polygon, Ring},
    records::ReachedTarget,
    route::RouteTransitionDescription,
    simulation::Simulation,
    stage::{StageId, StageKind},
    stage_description::{StageArea, StageDescription},
};

use crate::{
    agent::PyAgent,
    class::add_class,
    conversion::{Arg, Load, argument},
    errors::{call, call_detached, from_exception, invalid_value},
    geometry::PyGeometry,
    python_model::{PyOperationalModel, PythonModel, SimulationLink},
    routing::{PyFloorfieldOptions, PyLocation, PySpeedGrid, PyTravelTimeGrid, array},
    shared_simulation::SharedSimulation,
    transition,
};

/// The area of a target, or one to look for agents in.
pub enum Area {
    Polygon(PolyWithHoles),
    Boundary(Ring),
}

impl Load for Area {
    fn expected() -> String {
        "a shapely.Polygon or a sequence of points (x, y)".to_owned()
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        if let Some(polygon) = Load::load(object)? {
            return Ok(Some(Self::Polygon(polygon)));
        }
        Ok(Load::load(object)?.map(Self::Boundary))
    }
}

impl Area {
    fn boundary_without_holes(self) -> PyResult<Ring> {
        match self {
            Self::Polygon(polygon) if !polygon.holes.is_empty() => {
                Err(invalid_value("Polygon must not have holes"))
            }
            Self::Polygon(polygon) => Ok(polygon.outer),
            Self::Boundary(ring) => Ok(ring),
        }
    }

    fn polygon(self) -> PyResult<Polygon> {
        let ring = self.boundary_without_holes()?;
        call(|| Polygon::new(&ring))
    }
}

/// With the id of the region that each of them lies in.
type Areas = Vec<(Area, usize)>;

/// The speed field that a user passes, whatever numpy makes an array of.
struct SpeedField<'py>(Bound<'py, PyAny>);

impl<'py> FromPyObject<'_, 'py> for SpeedField<'py> {
    type Error = PyErr;

    fn extract(object: Borrowed<'_, 'py, PyAny>) -> PyResult<Self> {
        let py = object.py();
        let numpy = py.import(intern!(py, "numpy"))?;
        // In C order and nothing but numbers, so that it can be read as it lies in memory.
        let requirements = ["C_CONTIGUOUS", "ALIGNED", "ENSUREARRAY"];
        let float64 = numpy.getattr(intern!(py, "float64"))?;
        let array = numpy.call_method1(intern!(py, "require"), (&*object, float64, requirements));
        array.map(Self).map_err(|cause| {
            let error = PyTypeError::new_err("expected an array of numbers");
            error.set_cause(py, Some(cause));
            error
        })
    }
}

impl SpeedField<'_> {
    /// The values row by row. Fails unless the shape is (height, width) of the grid of the region:
    /// the floor field only checks the number of values, and a transposed array has the same number
    /// and would be taken row for column.
    fn flat(&self, simulation: &SharedSimulation, region_id: RegionId) -> PyResult<Vec<f64>> {
        let grid = simulation.call(|simulation| simulation.grid_info(region_id))?;
        let shape = [grid.height as usize, grid.width as usize];
        match self.0.extract::<PyReadonlyArray2<'_, f64>>() {
            Ok(values) if values.as_array().shape() == shape => Ok(values.as_slice()?.to_vec()),
            _ => {
                let geometry = simulation.call(|simulation| simulation.geo().cloned())?;
                let region = id_and_name(region_id, geometry.region_name(region_id));
                let [height, width] = shape;
                Err(invalid_value(format!(
                    "The speed field of region {region} needs shape ({height}, {width})."
                )))
            }
        }
    }
}

/// (agent id, target id or location, time, location)
type ReachedTargetItem<'py> = (u64, Bound<'py, PyAny>, f64, PyLocation);

// Nothing here is ever borrowed mutably, as a model written in Python may call back at any time: the
// simulator decides what is allowed then.
#[pyclass(
    name = "_Simulation",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PySimulation {
    simulation: Arc<SharedSimulation>,
    geometry: Py<PyGeometry>,
    /// Whether the model is written in Python.
    has_python_model: bool,
    /// How long the next iteration will probably take, in nanoseconds; `u64::MAX` if unknown.
    expected_time: AtomicU64,
}

/// Iterations that are likely to be shorter keep the GIL.
const WORTH_RELEASING_THE_GIL: Duration = Duration::from_micros(100);

impl PySimulation {
    pub fn shared(&self) -> &SharedSimulation {
        &self.simulation
    }

    /// `location` has to be one of this simulation.
    pub fn location(&self, location: Location) -> PyLocation {
        PyLocation::new(location, &self.geometry.get().0)
    }

    /// The next iteration solves floor fields again.
    fn speed_field_changed(&self) {
        self.expected_time.store(u64::MAX, Ordering::Relaxed);
    }

    fn add_stage(&self, kind: StageKind, areas: Areas, name: String) -> PyResult<u64> {
        let areas = areas.into_iter().map(|(area, region_id)| {
            Ok(StageArea {
                polygon: area.polygon()?,
                region_id: RegionId(region_id),
            })
        });
        let areas = areas.collect::<PyResult<_>>()?;
        let description = StageDescription { kind, areas };
        Ok(self
            .simulation
            .call(|simulation| simulation.add_stage(&description, name))?
            .get())
    }
}

#[pymethods]
impl PySimulation {
    /// The model is moved out of its Python object into the simulation, which must not be used
    /// afterwards. The geometry is shared: it can be used for further simulations or routing engines.
    #[new]
    #[pyo3(signature = (*, model, geometry, dt, floorfield_options, worker_count))]
    fn new(
        model: Option<&Bound<'_, PyOperationalModel>>,
        geometry: Option<Bound<'_, PyGeometry>>,
        dt: Arg<f64>,
        floorfield_options: &PyFloorfieldOptions,
        worker_count: Arg<usize>,
        py: Python<'_>,
    ) -> PyResult<Self> {
        let model = model.ok_or_else(|| PyValueError::new_err("model must not be None"))?;
        let link = SimulationLink::default();
        let model = model.get().take(&link)?;
        let geometry =
            geometry.ok_or_else(|| PyValueError::new_err("geometry must not be None"))?;
        let options = floorfield_options.options()?;
        let on = geometry.get().0.clone();
        let has_python_model = model.model_type() == OperationalModelType::CustomModel;
        let simulation = SharedSimulation::new(call_detached(py, || {
            Simulation::new(model, on, dt.0, options)?.with_worker_count(worker_count.0)
        })?);
        link.set(&simulation);
        Ok(Self {
            simulation,
            geometry: geometry.unbind(),
            has_python_model,
            expected_time: AtomicU64::new(u64::MAX),
        })
    }

    /// An independent copy of the simulation. `copy` is only called for a model written in Python: with
    /// `(model, states of all agents)`, to return the same copied.
    fn fork(&self, copy: &Bound<'_, PyAny>) -> PyResult<Self> {
        let link = SimulationLink::default();
        let fork = self.simulation.call(|simulation| {
            simulation.fork_with(|model, agents| {
                match (model as &dyn Any).downcast_ref::<PythonModel>() {
                    Some(model) => match model.fork_with(agents, copy, &link) {
                        Ok(model) => Ok(Box::new(model)),
                        Err(exception) => Err(from_exception(exception)),
                    },
                    None => model.fork(),
                }
            })
        })?;
        let simulation = SharedSimulation::new(fork);
        link.set(&simulation);
        Ok(Self {
            simulation,
            geometry: self.geometry.clone_ref(copy.py()),
            has_python_model: self.has_python_model,
            expected_time: AtomicU64::new(u64::MAX),
        })
    }

    // Asked by `copy.deepcopy` and `pickle`.
    fn __reduce__(&self) -> PyResult<()> {
        Err(PyTypeError::new_err(
            "cannot copy or pickle a simulation; Simulation.fork() copies a running one",
        ))
    }

    fn add_waypoint(&self, areas: Arg<Areas>, name: Arg<String>) -> PyResult<u64> {
        self.add_stage(StageKind::Waypoint, areas.0, name.0)
    }

    fn add_exit(&self, areas: Arg<Areas>, name: Arg<String>) -> PyResult<u64> {
        self.add_stage(StageKind::Exit, areas.0, name.0)
    }

    fn target_name(&self, target_id: Arg<u64>) -> PyResult<String> {
        self.simulation
            .call(|simulation| Ok(simulation.stage(target_id.0.into())?.name.clone()))
    }

    fn add_route(
        &self,
        py: Python<'_>,
        transitions: Arg<Vec<(Option<u64>, Py<PyAny>)>>,
        name: Arg<String>,
    ) -> PyResult<u64> {
        let transitions = transitions.0.into_iter().map(|(source, transition)| {
            Ok(RouteTransitionDescription {
                source: source.map(StageId::from),
                transition: transition::description(transition.bind(py))?,
            })
        });
        let transitions: Vec<_> = transitions.collect::<PyResult<_>>()?;
        Ok(self
            .simulation
            .call(|simulation| simulation.add_route(&transitions, name.0))?
            .get())
    }

    fn route_ids(&self) -> PyResult<Vec<u64>> {
        let ids = self.simulation.call(|simulation| simulation.route_ids())?;
        Ok(ids.into_iter().map(|id| id.get()).collect())
    }

    fn route_name(&self, route_id: Arg<u64>) -> PyResult<String> {
        self.simulation
            .call(|simulation| Ok(simulation.route(route_id.0.into())?.name.clone()))
    }

    #[pyo3(signature = (*, location, route_id, first_target_id, state, name))]
    fn add_agent(
        &self,
        location: &PyLocation,
        route_id: Arg<u64>,
        first_target_id: Option<Arg<u64>>,
        state: Arg<OperationalModelState>,
        name: Arg<String>,
    ) -> PyResult<u64> {
        let first_target = first_target_id.map(|id| id.0.into());
        let id = self.simulation.call(|simulation| {
            simulation.add_agent(
                &location.location,
                route_id.0.into(),
                first_target,
                state.0,
                name.0,
            )
        })?;
        Ok(id.get())
    }

    #[pyo3(signature = (*, location, steer_to, state, name))]
    fn add_steered_agent(
        &self,
        location: &PyLocation,
        steer_to: &PyLocation,
        state: Arg<OperationalModelState>,
        name: Arg<String>,
    ) -> PyResult<u64> {
        let id = self.simulation.call(|simulation| {
            simulation.add_steered_agent(&location.location, &steer_to.location, state.0, name.0)
        })?;
        Ok(id.get())
    }

    fn agent_named(&self, name: Arg<String>) -> PyResult<Option<u64>> {
        Ok(self
            .simulation
            .call(|simulation| simulation.agent_named(&name.0))?
            .map(|id| id.get()))
    }

    fn has_agent(&self, agent_id: Arg<u64>) -> PyResult<bool> {
        self.simulation
            .call(|simulation| simulation.has_agent(agent_id.0.into()))
    }

    fn reroute(
        &self,
        agent_id: Arg<u64>,
        route_id: Arg<u64>,
        first_target_id: Option<Arg<u64>>,
    ) -> PyResult<()> {
        let first_target = first_target_id.map(|id| id.0.into());
        self.simulation.call(|simulation| {
            simulation.reroute(agent_id.0.into(), route_id.0.into(), first_target)
        })
    }

    fn reroute_within_route(&self, agent_id: Arg<u64>, first_target_id: Arg<u64>) -> PyResult<()> {
        self.simulation.call(|simulation| {
            simulation.reroute_to_stage(agent_id.0.into(), first_target_id.0.into())
        })
    }

    fn steer(&self, agent_id: Arg<u64>, steer_to: &PyLocation) -> PyResult<()> {
        self.simulation.call(|simulation| {
            simulation.reroute_to_location(agent_id.0.into(), &steer_to.location)
        })
    }

    #[pyo3(signature = (agent_id, /))]
    fn mark_agent_for_removal(&self, agent_id: Arg<u64>) -> PyResult<()> {
        self.simulation
            .call(|simulation| simulation.mark_agent_for_removal(agent_id.0.into()))
    }

    /// (agent id, target id or location, time, location) per reached target, from index `since` on.
    #[pyo3(signature = (since = 0))]
    fn reached_targets<'py>(
        &self,
        py: Python<'py>,
        #[pyo3(from_py_with = argument)] since: usize,
    ) -> PyResult<Vec<ReachedTargetItem<'py>>> {
        let records = self
            .simulation
            .call(|simulation| simulation.reached_targets())?;
        let records = records.into_iter().skip(since).map(|record| {
            let target = match record.target {
                ReachedTarget::Stage(id) => id.get().into_pyobject(py)?.into_any(),
                ReachedTarget::Location(location) => {
                    Bound::new(py, self.location(location))?.into_any()
                }
            };
            let location = self.location(record.location);
            Ok((record.agent_id.get(), target, record.time, location))
        });
        records.collect()
    }

    /// (agent id, exit id or None, time) per removal.
    fn removed_agents(&self) -> PyResult<Vec<(u64, Option<u64>, f64)>> {
        let records = self
            .simulation
            .call(|simulation| simulation.removed_agents())?;
        let records = records.into_iter().map(|record| {
            let exit = record.exit.map(|id| id.get());
            (record.agent_id.get(), exit, record.time)
        });
        Ok(records.collect())
    }

    fn check_can_enter(&self, operation: Arg<String>) -> PyResult<()> {
        self.simulation
            .call(|simulation| simulation.check_can_enter(&operation.0))
    }

    fn check_not_running(&self, operation: Arg<String>) -> PyResult<()> {
        self.simulation
            .call(|simulation| simulation.check_not_running(&operation.0))
    }

    fn iterate(&self, py: Python<'_>) -> PyResult<()> {
        // Getting the GIL back takes up to 5 ms (`sys.getswitchinterval()`) if a thread is busy with
        // Python code. So short iterations keep it, which does not delay other threads either, as the
        // interpreter lets them in between two iterations. It does so while a model written in Python
        // runs, too, which needs the GIL for every agent.
        let expected = self.expected_time.load(Ordering::Relaxed);
        let iterate = |simulation: &Simulation| {
            let started = Instant::now();
            let result = simulation.iterate();
            let taken = u64::try_from(started.elapsed().as_nanos()).unwrap_or(u64::MAX);
            // At most twice as long as expected so far: a single long iteration is an accident.
            self.expected_time
                .store(taken.min(expected.saturating_mul(2)), Ordering::Relaxed);
            result
        };
        if self.has_python_model || Duration::from_nanos(expected) < WORTH_RELEASING_THE_GIL {
            self.simulation.call(iterate)
        } else {
            self.simulation.call_detached(py, iterate)
        }
    }

    fn worker_count(&self) -> PyResult<usize> {
        self.simulation.call(Simulation::worker_count)
    }

    fn close(&self) -> PyResult<()> {
        self.simulation.call(|simulation| simulation.close())
    }

    fn agent_count(&self) -> PyResult<usize> {
        self.simulation.call(|simulation| simulation.agent_count())
    }

    fn elapsed_time(&self) -> PyResult<f64> {
        self.simulation.call(|simulation| simulation.elapsed_time())
    }

    fn delta_time(&self) -> PyResult<f64> {
        self.simulation.call(|simulation| simulation.dt())
    }

    fn iteration_count(&self) -> PyResult<u64> {
        self.simulation.call(|simulation| simulation.iteration())
    }

    fn agent_ids(&self) -> PyResult<Vec<u64>> {
        self.simulation.call(|simulation| {
            let agents = simulation.agents()?;
            Ok(agents.iter().map(|agent| agent.id.get()).collect())
        })
    }

    /// (ids, xyz, region ids) of all agents as arrays of shape (n,), (n, 3) and (n,).
    #[expect(clippy::type_complexity, reason = "three arrays")]
    fn agent_locations<'py>(
        &self,
        py: Python<'py>,
    ) -> PyResult<(
        Bound<'py, PyArray1<u64>>,
        Bound<'py, PyArray2<f64>>,
        Bound<'py, PyArray1<u64>>,
    )> {
        let (ids, locations): (Vec<u64>, Vec<Location>) = self.simulation.call(|simulation| {
            let agents = simulation.agents()?;
            let agents = agents.iter().map(|agent| (agent.id.get(), agent.location));
            Ok(agents.unzip())
        })?;
        let count = ids.len();
        let coordinates: Vec<[f64; 3]> = locations
            .iter()
            .map(|location| [location.xy().x, location.xy().y, location.z()])
            .collect();
        let region_ids: Vec<u64> = locations
            .iter()
            .map(|location| location.region().0 as u64)
            .collect();
        Ok((
            array(py, [count], &ids)?,
            array(py, [count, 3], coordinates.as_flattened())?,
            array(py, [count], &region_ids)?,
        ))
    }

    fn agent(slf: &Bound<'_, Self>, agent_id: Arg<u64>) -> PyResult<PyAgent> {
        PyAgent::new(slf, agent_id.0.into())
    }

    fn target_ids(&self) -> PyResult<Vec<u64>> {
        let ids = self.simulation.call(|simulation| simulation.stage_ids())?;
        Ok(ids.into_iter().map(|id| id.get()).collect())
    }

    /// By region id.
    fn default_speed_fields(&self) -> PyResult<BTreeMap<usize, PySpeedGrid>> {
        let fields = self
            .simulation
            .call(|simulation| simulation.default_speed_fields())?;
        let fields = fields.into_iter();
        Ok(fields.map(|(id, grid)| (id.0, PySpeedGrid(grid))).collect())
    }

    /// By region id; None for a region without a speed field of its own.
    fn custom_speed_fields(
        &self,
        target_id: Arg<u64>,
    ) -> PyResult<BTreeMap<usize, Option<PySpeedGrid>>> {
        let fields = self
            .simulation
            .call(|simulation| simulation.custom_speed_fields(target_id.0.into()))?;
        let fields = fields.into_iter();
        Ok(fields
            .map(|(id, grid)| (id.0, grid.map(PySpeedGrid)))
            .collect())
    }

    fn has_custom_speed_field(&self, target_id: Arg<u64>, region_id: Arg<usize>) -> PyResult<bool> {
        self.simulation.call(|simulation| {
            simulation.has_custom_speed_field(target_id.0.into(), RegionId(region_id.0))
        })
    }

    fn set_default_speed_field(
        &self,
        region_id: Arg<usize>,
        values: SpeedField<'_>,
    ) -> PyResult<()> {
        self.speed_field_changed();
        let region_id = RegionId(region_id.0);
        let values = values.flat(&self.simulation, region_id)?;
        self.simulation
            .call(|simulation| simulation.set_default_speed_field(region_id, &values))
    }

    fn set_custom_speed_field(
        &self,
        target_id: Arg<u64>,
        region_id: Arg<usize>,
        values: SpeedField<'_>,
    ) -> PyResult<()> {
        self.speed_field_changed();
        let region_id = RegionId(region_id.0);
        let values = values.flat(&self.simulation, region_id)?;
        self.simulation.call(|simulation| {
            simulation.set_custom_speed_field(target_id.0.into(), region_id, &values)
        })
    }

    fn clear_custom_speed_field(&self, target_id: Arg<u64>, region_id: Arg<usize>) -> PyResult<()> {
        self.speed_field_changed();
        self.simulation.call(|simulation| {
            simulation.clear_custom_speed_field(target_id.0.into(), RegionId(region_id.0))
        })
    }

    /// By region id.
    fn travel_times(
        &self,
        py: Python<'_>,
        target_id: Arg<u64>,
    ) -> PyResult<BTreeMap<usize, PyTravelTimeGrid>> {
        let grids = self
            .simulation
            .call_detached(py, |simulation| simulation.travel_times(target_id.0.into()))?;
        let grids = grids.into_iter();
        Ok(grids
            .map(|(id, grid)| (id.0, PyTravelTimeGrid(grid)))
            .collect())
    }

    fn travel_time(&self, target_id: Arg<u64>, location: &PyLocation) -> PyResult<f64> {
        self.simulation
            .call(|simulation| simulation.travel_time(target_id.0.into(), &location.location))
    }

    fn agents_in_range(&self, location: &PyLocation, distance: Arg<f64>) -> PyResult<Vec<u64>> {
        let ids = self
            .simulation
            .call(|simulation| simulation.agents_in_range(&location.location, distance.0))?;
        Ok(ids.into_iter().map(|id| id.get()).collect())
    }

    fn agents_in_polygon(&self, polygon: Arg<Area>, region_id: Arg<usize>) -> PyResult<Vec<u64>> {
        let polygon = polygon.0.polygon()?;
        let ids = self
            .simulation
            .call(|simulation| simulation.agents_in_polygon(&polygon, RegionId(region_id.0)))?;
        Ok(ids.into_iter().map(|id| id.get()).collect())
    }

    #[pyo3(signature = (status, /))]
    fn set_tracing(&self, status: &Bound<'_, PyAny>) -> PyResult<()> {
        let status = status.is_truthy()?;
        self.simulation
            .call(|simulation| simulation.set_tracing(status))
    }

    #[pyo3(signature = (level, /))]
    fn set_timer_log_level(&self, level: Arg<usize>) {
        let simulation = self.simulation.at_any_time();
        simulation.set_timer_log_level(log_level(level.0));
    }

    fn get_geometry(&self, py: Python<'_>) -> PyResult<Py<PyGeometry>> {
        self.simulation
            .call(|simulation| simulation.geo().map(drop))?;
        Ok(self.geometry.clone_ref(py))
    }

    #[pyo3(signature = (name, probe_log_level, /))]
    fn push_timer(&self, name: Arg<String>, probe_log_level: Arg<usize>) {
        let simulation = self.simulation.at_any_time();
        simulation.push_timer(&name.0, log_level(probe_log_level.0));
    }

    #[pyo3(signature = (name, /))]
    fn pop_timer(&self, name: Arg<String>) {
        self.simulation.at_any_time().pop_timer(&name.0);
    }

    #[pyo3(signature = (name, /))]
    fn get_duration(&self, name: Arg<String>) -> u64 {
        self.simulation.at_any_time().timer_duration(&name.0)
    }

    fn get_durations(&self) -> BTreeMap<String, u64> {
        self.simulation.at_any_time().timer_durations()
    }
}

/// Every level that does not fit is above all there are.
fn log_level(level: usize) -> i32 {
    level.try_into().unwrap_or(i32::MAX)
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PySimulation>(m, &[])
}
