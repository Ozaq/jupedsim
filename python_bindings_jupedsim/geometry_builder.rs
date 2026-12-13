// SPDX-License-Identifier: LGPL-3.0-or-later

use std::sync::Arc;

use pyo3::{
    exceptions::PyTypeError,
    prelude::*,
    types::{PyDict, PyTuple},
};
use simulator::{
    geometry::{GeometryBuilder, RegionId},
    id_and_name::id_and_name,
    line_segment::LineSegment,
    polygon::{PolyWithHoles, Ring},
};

use crate::{
    class::add_class,
    conversion::{Arg, argument, drop_closing_vertex},
    errors::{call, invalid_value},
    geometry::PyGeometry,
    late::Late,
    region::{PyRegion, RegionScope},
    turns::Turns,
};

/// Assembles the walkable area of a simulation from regions.
///
/// Flat regions (floors) are added with :meth:`add_region` and joined by inclined
/// connectors (stairs, ramps) with :meth:`connect_regions`. :meth:`build` creates the
/// :class:`~jupedsim.Geometry` that is passed to :class:`~jupedsim.Simulation`:
///
/// .. code:: python
///
///     geo_builder = jps.GeometryBuilder()
///     room = geo_builder.add_region(
///         boundary=[(0, 0), (10, 0), (10, 10), (0, 10)], height=0.0
///     )
///     simulation = jps.Simulation(
///         model=jps.CollisionFreeSpeedModel(), geometry=geo_builder.build()
///     )
#[pyclass(
    name = "GeometryBuilder",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyGeometryBuilder {
    builder: Late<ScopedGeometryBuilder>,
    turns: Arc<Turns>,
}

/// A `GeometryBuilder` with the scope its regions share.
#[derive(Default)]
struct ScopedGeometryBuilder {
    builder: GeometryBuilder,
    scope: Arc<RegionScope>,
}

impl ScopedGeometryBuilder {
    fn region(&self, id: RegionId, name: String) -> PyRegion {
        PyRegion {
            scope: self.scope.clone(),
            id,
            name,
        }
    }

    fn own(&self, region: &PyRegion) -> PyResult<RegionId> {
        if !Arc::ptr_eq(&region.scope, &self.scope) {
            return Err(invalid_value(format!(
                "Region {} belongs to another GeometryBuilder.",
                id_and_name(region.id, &region.name)
            )));
        }
        Ok(region.id)
    }
}

#[pymethods]
impl PyGeometryBuilder {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs), text_signature = "()")]
    fn new(_args: &Bound<'_, PyTuple>, _kwargs: Option<&Bound<'_, PyDict>>) -> Self {
        Self {
            builder: Late::empty("GeometryBuilder"),
            turns: Arc::default(),
        }
    }

    fn __init__(&self) -> PyResult<()> {
        self.builder.set(ScopedGeometryBuilder::default())
    }

    /// Add a flat region.
    ///
    /// The region is given either as ``polygon`` or as ``boundary`` with optional
    /// ``holes``. Rings are closed automatically; repeating the first point at the end
    /// is optional.
    ///
    /// Args:
    ///     polygon: Walkable area of the region; its interiors become holes.
    ///     boundary: Points of the outer boundary.
    ///     holes: Point lists of the holes, each strictly inside the boundary.
    ///     height: Height (z coordinate) of the region [m].
    ///     name: Unique among the regions of the geometry, unless empty, which
    ///         means no name. Used in :meth:`~jupedsim.Geometry.region` and in
    ///         messages.
    ///
    /// Returns:
    ///     Handle to the new region.
    ///
    /// Raises:
    ///     SimulationError: If the boundary or a hole is not simple or has fewer than
    ///         three distinct points, a hole does not lie strictly inside the boundary
    ///         or overlaps or touches another hole, walls of the region come closer
    ///         than 2.5 cm to each other, a coordinate or the height is not finite
    ///         or larger than 100 km in magnitude, or the region overlaps or touches a
    ///         region at the same height, or overlaps one less than 1.5 m above or
    ///         below it, or the name is already used.
    #[pyo3(signature = (*, polygon = None, boundary = None, holes = None, height, name = String::new()),
           text_signature = "($self, *, polygon=..., boundary=..., holes=[], height, name='')")]
    fn add_region(
        &self,
        polygon: Option<&Bound<'_, PyAny>>,
        boundary: Option<&Bound<'_, PyAny>>,
        holes: Option<&Bound<'_, PyAny>>,
        height: Arg<f64>,
        #[pyo3(from_py_with = argument)] name: String,
    ) -> PyResult<PyRegion> {
        let polygon = match (polygon, boundary) {
            (Some(polygon), None) if holes.is_none() => argument::<PolyWithHoles>(polygon)?,
            (None, Some(boundary)) => {
                let mut outer: Ring = argument(boundary)?;
                let mut holes: Vec<Ring> = match holes {
                    Some(holes) => argument(holes)?,
                    None => Vec::new(),
                };
                // Accept closed point lists.
                drop_closing_vertex(&mut outer);
                holes.iter_mut().for_each(drop_closing_vertex);
                PolyWithHoles { outer, holes }
            }
            _ => {
                return Err(PyTypeError::new_err(
                    "add_region() takes either a polygon, or a boundary with optional holes",
                ));
            }
        };
        self.turns.attached(|| {
            self.builder.write(|b| {
                let id = call(|| b.builder.add_region(&polygon, height.0, &name))?;
                Ok(b.region(id, name))
            })
        })
    }

    /// Join two regions by a connector, e.g. a stair or a ramp.
    ///
    /// The connector is the planar quadrilateral spanned by one edge of each region.
    /// It is a region of its own and cannot be connected again. Unlike
    /// :meth:`add_region`, it does not check the headroom to other regions; only
    /// :meth:`build` rejects a connector that passes through another region.
    ///
    /// Args:
    ///     from_region: The first region.
    ///     from_edge: Edge of the first region's boundary or of one of its holes,
    ///         given by its two end points.
    ///     to_region: The second region.
    ///     to_edge: Edge of the second region's boundary or of one of its holes.
    ///     name: Unique among the regions of the geometry, unless empty, which
    ///         means no name.
    ///
    /// Returns:
    ///     Handle to the connector region.
    ///
    /// Raises:
    ///     SimulationError: If a region belongs to another builder or is a connector,
    ///         both regions are the same, an edge is not an edge of its region or
    ///         already carries a connector, the connector is not simple in the (x, y)
    ///         plane, does not lie outside of both regions, is not planar (the edges of
    ///         regions at different heights must be parallel), is too steep to walk, or
    ///         its walls come closer than 2.5 cm to each other, or the name is already
    ///         used.
    #[pyo3(signature = (*, from_region, from_edge, to_region, to_edge, name = String::new()),
           text_signature = "($self, *, from_region, from_edge, to_region, to_edge, name='')")]
    fn connect_regions(
        &self,
        from_region: &PyRegion,
        from_edge: Arg<LineSegment>,
        to_region: &PyRegion,
        to_edge: Arg<LineSegment>,
        #[pyo3(from_py_with = argument)] name: String,
    ) -> PyResult<PyRegion> {
        self.turns.attached(|| {
            self.builder.write(|b| {
                let (from, to) = (b.own(from_region)?, b.own(to_region)?);
                let id = call(|| {
                    b.builder
                        .connect_regions(from, from_edge.0, to, to_edge.0, &name)
                })?;
                Ok(b.region(id, name))
            })
        })
    }

    /// Create the geometry from the regions and connectors added so far.
    ///
    /// After success, the builder cannot be used any more, and its region handles
    /// refer to the geometry; after an error, it is left unchanged.
    ///
    /// Returns:
    ///     The :class:`~jupedsim.Geometry` to pass to :class:`~jupedsim.Simulation`.
    ///
    /// Raises:
    ///     SimulationError: If no region was added, two vertices of different
    ///         regions are closer than 2.5 cm, or the regions do not form one
    ///         connected walkable surface without parts passing through each other.
    ///         Regions cannot be removed; where fixing the error needs that, add the
    ///         geometry to a new builder.
    fn build(&self, py: Python<'_>) -> PyResult<PyGeometry> {
        self.turns.detached(py, || {
            self.builder.write(|b| {
                let geometry = call(|| b.builder.build())?;
                // A builder builds only once.
                let _ = b.scope.geometry.set(geometry.clone());
                Ok(PyGeometry(geometry))
            })
        })
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyGeometryBuilder>(m, &[])
}
