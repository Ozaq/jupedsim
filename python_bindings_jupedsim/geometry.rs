// SPDX-License-Identifier: LGPL-3.0-or-later

use std::sync::Arc;

use pyo3::{
    prelude::*,
    types::{PyBool, PyInt, PyString},
};
use simulator::{
    geometry::{Geometry, RegionId},
    kernel::Point3,
    polygon::{PolyWithHoles, as_wkt},
};

use crate::{
    class::add_class,
    conversion::{Arg, point_xyz},
    errors::{call, invalid_type, not_found},
    region::PyRegion,
};

/// A polygon with holes in the (x, y) plane, e.g. the walkable area of one region.
#[pyclass(
    name = "Polygon2D",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyPolygon2d(pub PolyWithHoles);

#[pymethods]
impl PyPolygon2d {
    /// The polygon as WKT; every coordinate reads back to the exact same value.
    fn as_wkt(&self) -> PyResult<String> {
        call(|| as_wkt(&self.0))
    }
}

#[pyclass(
    name = "Geometry",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyGeometry(pub Arc<Geometry>);

#[pymethods]
impl PyGeometry {
    // Nothing can change a geometry.
    fn __deepcopy__(slf: Py<Self>, _memo: &Bound<'_, PyAny>) -> Py<Self> {
        slf
    }

    #[pyo3(signature = (point, /))]
    fn is_valid_location(&self, point: Arg<Point3>) -> PyResult<bool> {
        call(|| self.0.is_valid_location(point.0))
    }

    /// Look a region up by id or by name.
    ///
    /// Raises:
    ///     KeyError: If no region has this id or name.
    ///     TypeError: If ``key`` is neither an int nor a str.
    fn region(&self, key: &Bound<'_, PyAny>) -> PyResult<PyRegion> {
        if key.is_instance_of::<PyInt>() && !key.is_instance_of::<PyBool>() {
            // What does not fit into an usize is no id either.
            return match key.extract::<usize>() {
                Ok(id) if id < self.0.region_count() => Ok(PyRegion::of(&self.0, RegionId(id))),
                _ => Err(not_found(format!("no region with id {}", key.str()?))),
            };
        }
        let Ok(name) = key.cast::<PyString>() else {
            return Err(invalid_type(format!(
                "key must be a region id or name, got {}",
                key.get_type().name()?
            )));
        };
        // The empty name is the name of no region: those without one have it.
        let name = name.to_string_lossy();
        self.0
            .region_ids()
            .find(|id| !name.is_empty() && self.0.region_name(*id) == name)
            .map(|id| PyRegion::of(&self.0, id))
            .ok_or_else(|| not_found(format!("no region named '{name}'")))
    }

    /// All regions, in ascending order of their ids.
    fn regions(&self) -> Vec<PyRegion> {
        self.0
            .region_ids()
            .map(|id| PyRegion::of(&self.0, id))
            .collect()
    }

    fn region_count(&self) -> usize {
        self.0.region_count()
    }

    fn region_id_per_face(&self) -> Vec<usize> {
        self.0.region_split().region.iter().map(|id| id.0).collect()
    }

    fn vertices(&self) -> Vec<(f64, f64, f64)> {
        self.0.vertices().iter().map(point_xyz).collect()
    }

    fn triangles(&self) -> Vec<[usize; 3]> {
        self.0.triangles()
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyPolygon2d>(m, &[])?;
    add_class::<PyGeometry>(m, &[])
}
