// SPDX-License-Identifier: LGPL-3.0-or-later

use std::sync::Arc;

use numpy::{Element, PyArray, PyArray2, PyArray3, PyArrayMethods, ndarray::Dimension};
use pyo3::{
    prelude::*,
    types::{PyDict, PyTuple},
};
use simulator::{
    floorfield_routing_engine::{FloorfieldOptions, GridInfo, SpeedGrid, TravelTimeGrid},
    geometry::{Geometry, Location},
    kernel::Point3,
    surface_mesh_shortest_path_routing_engine::SurfaceMeshShortestPathRoutingEngine,
};

use crate::{
    class::add_class,
    conversion::{Arg, argument, point_xy, point_xyz, repr, xy},
    errors::{call, internal_error},
    geometry::PyGeometry,
    late::Late,
    region::PyRegion,
};

/// Parameters of the floor fields used to route agents to their stage areas.
///
/// Args:
///     cell_size: Edge length of a floor field grid cell [m]. Smaller cells give
///         smoother routes at the cost of memory and setup time.
///     wall_influence_radius: Distance from walls within which the default speed field
///         is reduced, so agents are not routed too close to walls [m]. The speed falls
///         linearly from 1 m/s at this distance to 0.01 m/s at the wall.
#[pyclass(
    name = "FloorfieldOptions",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyFloorfieldOptions(Late<FloorfieldOptions>);

impl PyFloorfieldOptions {
    pub fn options(&self) -> PyResult<FloorfieldOptions> {
        self.0.read(|options| Ok(*options))
    }
}

#[pymethods]
impl PyFloorfieldOptions {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs),
           text_signature = "(*, cell_size=0.2, wall_influence_radius=0.3)")]
    fn new(_args: &Bound<'_, PyTuple>, _kwargs: Option<&Bound<'_, PyDict>>) -> Self {
        Self(Late::empty("FloorfieldOptions"))
    }

    #[pyo3(signature = (*, cell_size = FloorfieldOptions::default().cell_size,
                        wall_influence_radius = FloorfieldOptions::default().wall_influence_radius))]
    fn __init__(
        &self,
        #[pyo3(from_py_with = argument)] cell_size: f64,
        #[pyo3(from_py_with = argument)] wall_influence_radius: f64,
    ) -> PyResult<()> {
        self.0.set(FloorfieldOptions {
            cell_size,
            wall_influence_radius,
        })
    }

    #[getter]
    fn cell_size(&self) -> PyResult<f64> {
        Ok(self.options()?.cell_size)
    }

    #[setter]
    fn set_cell_size(&self, value: Arg<f64>) -> PyResult<()> {
        self.0.write(|options| {
            options.cell_size = value.0;
            Ok(())
        })
    }

    #[getter]
    fn wall_influence_radius(&self) -> PyResult<f64> {
        Ok(self.options()?.wall_influence_radius)
    }

    #[setter]
    fn set_wall_influence_radius(&self, value: Arg<f64>) -> PyResult<()> {
        self.0.write(|options| {
            options.wall_influence_radius = value.0;
            Ok(())
        })
    }

    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        let options = self.options()?;
        Ok(format!(
            "FloorfieldOptions(cell_size={}, wall_influence_radius={})",
            repr(options.cell_size, py)?,
            repr(options.wall_influence_radius, py)?,
        ))
    }
}

/// A new array that owns `values`, which are in C order.
pub fn array<'py, T: Element + Copy, D: Dimension>(
    py: Python<'py>,
    shape: impl numpy::ndarray::IntoDimension<Dim = D>,
    values: impl ExactSizeIterator<Item = T>,
) -> PyResult<Bound<'py, PyArray<T, D>>> {
    let array = PyArray::<T, D>::zeros(py, shape, false);
    {
        let mut array = array.readwrite();
        let array = array.as_slice_mut()?;
        if array.len() != values.len() {
            return Err(internal_error(format!(
                "A grid of {} cells holds {} values",
                array.len(),
                values.len()
            )));
        }
        for (element, value) in array.iter_mut().zip(values) {
            *element = value;
        }
    }
    Ok(array)
}

/// (height, width)
fn shape(info: &GridInfo) -> [usize; 2] {
    [info.height as usize, info.width as usize]
}

/// (x_min, x_max, y_min, y_max)
fn extent(info: &GridInfo) -> (f64, f64, f64, f64) {
    (
        info.origin.x,
        info.origin.x + f64::from(info.width) * info.cell_size,
        info.origin.y,
        info.origin.y + f64::from(info.height) * info.cell_size,
    )
}

fn grid_repr(class: &str, info: &GridInfo, py: Python<'_>) -> PyResult<String> {
    Ok(format!(
        "{class}(origin=({}, {}), width={}, height={}, cell_size={})",
        repr(info.origin.x, py)?,
        repr(info.origin.y, py)?,
        info.width,
        info.height,
        repr(info.cell_size, py)?,
    ))
}

/// Travel times and walking directions to one stage over the floor field grid of one
/// region.
///
/// Get one from :func:`~jupedsim.Simulation.travel_times`. All regions share one
/// lattice, so the grids of neighbouring regions line up cell for cell. Plot one
/// with matplotlib:
///
/// .. code:: python
///
///     grid = sim.travel_times(exit_id)[room]
///     plt.imshow(
///         numpy.ma.masked_invalid(grid.values),
///         origin="lower",
///         extent=grid.extent,
///     )
#[pyclass(
    name = "TravelTimeGrid",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyTravelTimeGrid(pub TravelTimeGrid);

#[pymethods]
impl PyTravelTimeGrid {
    /// Lower-left corner of cell (0, 0) in metres.
    #[getter]
    fn origin(&self) -> (f64, f64) {
        point_xy(self.0.info.origin)
    }

    /// Number of cells along x.
    #[getter]
    fn width(&self) -> u32 {
        self.0.info.width
    }

    /// Number of cells along y.
    #[getter]
    fn height(&self) -> u32 {
        self.0.info.height
    }

    /// Edge length of a cell in metres.
    #[getter]
    fn cell_size(&self) -> f64 {
        self.0.info.cell_size
    }

    /// ``(x_min, x_max, y_min, y_max)``
    #[getter]
    fn extent(&self) -> (f64, f64, f64, f64) {
        extent(&self.0.info)
    }

    /// Travel times in seconds as an array of shape ``(height, width)``; row 0 is the lowest. Zero inside the target's area, ``inf`` where a cell is not walkable. Each access returns a new copy.
    #[getter]
    fn values<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        array(py, shape(&self.0.info), self.0.values.iter().copied())
    }

    /// Walking directions as unit vectors ``(x, y)`` in an array of shape ``(height, width, 2)``, laid out like :attr:`values`: the direction an agent at a cell's centre is sent along. Zero inside the target's area, ``nan`` where a cell is not walkable. Each access returns a new copy.
    #[getter]
    fn directions<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray3<f64>>> {
        let [height, width] = shape(&self.0.info);
        let directions: Vec<f64> = self.0.directions.iter().flat_map(|d| [d.x, d.y]).collect();
        array(py, [height, width, 2], directions.into_iter())
    }

    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        grid_repr("TravelTimeGrid", &self.0.info, py)
    }
}

/// Walking speeds over the floor field grid of one region, the same grid as
/// :class:`~jupedsim.TravelTimeGrid`'s.
///
/// Get one from :func:`~jupedsim.Simulation.default_speed_fields` or
/// :func:`~jupedsim.Simulation.custom_speed_fields`, change its values and hand them
/// back with :func:`~jupedsim.Simulation.set_default_speed_field` or
/// :func:`~jupedsim.Simulation.set_custom_speed_field`, for example to route agents
/// around smoke:
///
/// .. code:: python
///
///     grid = sim.default_speed_fields()[room]
///     x, y = grid.cell_centers
///     sim.set_default_speed_field(room, grid.values * visibility(x, y))
#[pyclass(
    name = "SpeedGrid",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PySpeedGrid(pub SpeedGrid);

#[pymethods]
impl PySpeedGrid {
    /// Lower-left corner of cell (0, 0) in metres.
    #[getter]
    fn origin(&self) -> (f64, f64) {
        point_xy(self.0.info.origin)
    }

    /// Number of cells along x.
    #[getter]
    fn width(&self) -> u32 {
        self.0.info.width
    }

    /// Number of cells along y.
    #[getter]
    fn height(&self) -> u32 {
        self.0.info.height
    }

    /// Edge length of a cell in metres.
    #[getter]
    fn cell_size(&self) -> f64 {
        self.0.info.cell_size
    }

    /// ``(x_min, x_max, y_min, y_max)``
    #[getter]
    fn extent(&self) -> (f64, f64, f64, f64) {
        extent(&self.0.info)
    }

    /// Speeds in m/s as an array of shape ``(height, width)``; row 0 is the lowest. Positive where a cell is walkable, 0 elsewhere. Each access returns a new copy.
    #[getter]
    fn values<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        array(py, shape(&self.0.info), self.0.values.iter().copied())
    }

    /// ``(x, y)``: the coordinates of every cell's centre in metres, two arrays laid out like :attr:`values`.
    #[getter]
    #[expect(clippy::type_complexity, reason = "a pair of arrays")]
    fn cell_centers<'py>(
        &self,
        py: Python<'py>,
    ) -> PyResult<(Bound<'py, PyArray2<f64>>, Bound<'py, PyArray2<f64>>)> {
        let info = &self.0.info;
        let [height, width] = shape(info);
        let cells = (0..height).flat_map(|row| (0..width).map(move |column| (row, column)));
        let center = |start: f64, index: usize| start + (index as f64 + 0.5) * info.cell_size;
        let (xs, ys): (Vec<f64>, Vec<f64>) = cells
            .map(|(row, column)| (center(info.origin.x, column), center(info.origin.y, row)))
            .unzip();
        Ok((
            array(py, [height, width], xs.into_iter())?,
            array(py, [height, width], ys.into_iter())?,
        ))
    }

    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        grid_repr("SpeedGrid", &self.0.info, py)
    }
}

/// A point on the walkable surface, together with the region it lies in.
///
/// Locations cannot be created directly, get them from a region or an agent:
///
/// .. code:: python
///
///     upper_floor.at(x, y)
///     sim.agent(agent_id).location
///
/// A location is read-only. It does not move with an agent: read
/// :attr:`~jupedsim.Agent.location` again to get the agent's current
/// location.
#[pyclass(
    name = "Location",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyLocation {
    pub location: Location,
    /// The geometry it lies on.
    geometry: Arc<Geometry>,
}

impl PyLocation {
    pub fn new(location: Location, geometry: &Arc<Geometry>) -> Self {
        Self {
            location,
            geometry: geometry.clone(),
        }
    }
}

#[pymethods]
impl PyLocation {
    /// x coordinate in metres.
    #[getter]
    fn x(&self) -> f64 {
        self.location.xy().x
    }

    /// y coordinate in metres.
    #[getter]
    fn y(&self) -> f64 {
        self.location.xy().y
    }

    /// ``(x, y)`` in metres.
    #[getter]
    fn xy(&self) -> (f64, f64) {
        point_xy(self.location.xy())
    }

    /// Height of the surface here, in metres.
    #[getter]
    fn z(&self) -> f64 {
        self.location.z()
    }

    /// Id of the region this location lies in.
    #[getter]
    fn region_id(&self) -> usize {
        self.location.region()
    }

    /// Region this location lies in.
    #[getter]
    fn region(&self) -> PyRegion {
        PyRegion::of(&self.geometry, self.location.region())
    }

    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        Ok(format!(
            "Location({}, {}, {})",
            repr(self.x(), py)?,
            repr(self.y(), py)?,
            repr(self.z(), py)?
        ))
    }
}

#[pyclass(
    name = "SurfaceMeshShortestPathRoutingEngine",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PySurfaceMeshShortestPathRoutingEngine(Late<SurfaceMeshShortestPathRoutingEngine>);

#[pymethods]
impl PySurfaceMeshShortestPathRoutingEngine {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs), text_signature = "(geometry)")]
    fn new(_args: &Bound<'_, PyTuple>, _kwargs: Option<&Bound<'_, PyDict>>) -> Self {
        Self(Late::empty("SurfaceMeshShortestPathRoutingEngine"))
    }

    fn __init__(&self, geometry: &PyGeometry) -> PyResult<()> {
        let wall_clearance = SurfaceMeshShortestPathRoutingEngine::DEFAULT_WALL_CLEARANCE;
        let geometry = geometry.0.clone();
        self.0.set(call(|| {
            SurfaceMeshShortestPathRoutingEngine::new(geometry, wall_clearance)
        })?)
    }

    #[pyo3(signature = (point, /))]
    fn is_valid_location(&self, point: Arg<Point3>) -> PyResult<bool> {
        self.0
            .read(|engine| call(|| engine.is_valid_location(point.0)))
    }

    #[pyo3(signature = (source, target, /))]
    fn get_shortest_path(
        &self,
        source: Arg<Point3>,
        target: Arg<Point3>,
    ) -> PyResult<Vec<(f64, f64, f64)>> {
        let path = self
            .0
            .write(|engine| call(|| engine.get_shortest_path(source.0, target.0)))?;
        Ok(path.iter().map(point_xyz).collect())
    }

    #[pyo3(signature = (source, target, /))]
    fn get_orientation(&self, source: &PyLocation, target: &PyLocation) -> PyResult<(f64, f64)> {
        self.0
            .write(|engine| call(|| engine.get_orientation(&source.location, &target.location)))
            .map(xy)
    }

    fn wall_clearance(&self) -> PyResult<f64> {
        self.0.read(|engine| Ok(engine.wall_clearance()))
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyFloorfieldOptions>(m, &["cell_size", "wall_influence_radius"])?;
    add_class::<PyTravelTimeGrid>(m, &[])?;
    add_class::<PySpeedGrid>(m, &[])?;
    add_class::<PyLocation>(m, &[])?;
    add_class::<PySurfaceMeshShortestPathRoutingEngine>(m, &[])
}
