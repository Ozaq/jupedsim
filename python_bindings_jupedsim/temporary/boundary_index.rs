// SPDX-License-Identifier: LGPL-3.0-or-later

use std::sync::Arc;

use pyo3::prelude::*;
use simulator::geometry::{
    Geometry,
    boundary_index::{BoundaryIndex, NaiveBoundaryIndex, PortalBoundaryIndex},
};

use crate::{
    class::add_class,
    conversion::{Arg, point_xy},
    errors::{call, invalid_value},
    geometry::PyGeometry,
    routing::PyLocation,
};

#[pyclass(
    name = "BoundaryIndex",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyBoundaryIndex {
    index: Box<dyn BoundaryIndex>,
    geometry: Arc<Geometry>,
}

type Segment = ((f64, f64), (f64, f64));

#[pymethods]
impl PyBoundaryIndex {
    #[pyo3(signature = (location, distance, /))]
    fn query(&self, location: &PyLocation, distance: Arg<f64>) -> PyResult<Vec<Segment>> {
        if !location.location.belongs_to(&self.geometry) {
            return Err(invalid_value(
                "The location belongs to another geometry than the index.",
            ));
        }
        let segments = call(|| self.index.query(&location.location, distance.0))?;
        Ok(segments
            .into_iter()
            .map(|segment| (point_xy(segment.p1), point_xy(segment.p2)))
            .collect())
    }
}

#[pyfunction]
#[pyo3(signature = (geometry, /))]
fn make_naive_boundary_index(geometry: &PyGeometry) -> PyResult<PyBoundaryIndex> {
    let geometry = geometry.0.clone();
    let index = call(|| NaiveBoundaryIndex::new(geometry.mesh(), geometry.region_split()))?;
    Ok(PyBoundaryIndex {
        index: Box::new(index),
        geometry,
    })
}

#[pyfunction]
#[pyo3(signature = (geometry, /))]
fn make_portal_boundary_index(geometry: &PyGeometry) -> PyResult<PyBoundaryIndex> {
    let geometry = geometry.0.clone();
    let index = call(|| PortalBoundaryIndex::new(geometry.mesh(), geometry.region_split()))?;
    Ok(PyBoundaryIndex {
        index: Box::new(index),
        geometry,
    })
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(make_naive_boundary_index, m)?)?;
    m.add_function(wrap_pyfunction!(make_portal_boundary_index, m)?)?;
    add_class::<PyBoundaryIndex>(m, &[])
}
