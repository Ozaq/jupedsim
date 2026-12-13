// SPDX-License-Identifier: LGPL-3.0-or-later

use std::sync::{Arc, OnceLock};

use pyo3::prelude::*;
use simulator::{
    geometry::{Geometry, RegionId},
    id_and_name::id_and_name,
    kernel::Point,
};

use crate::{
    class::add_class,
    conversion::{Arg, repr},
    errors::{call, simulation_error},
    geometry::PyPolygon2d,
    routing::PyLocation,
};

/// The geometry the regions of one `GeometryBuilder` belong to, once it is built.
#[derive(Default)]
pub struct RegionScope {
    pub geometry: OnceLock<Arc<Geometry>>,
}

/// Handle to a region of a geometry: a floor, or a connector such as a staircase.
///
/// Returned by :meth:`~jupedsim.GeometryBuilder.add_region`,
/// :meth:`~jupedsim.GeometryBuilder.connect_regions`, :meth:`~jupedsim.Geometry.region`,
/// :meth:`~jupedsim.Geometry.regions` and :attr:`~jupedsim.Location.region`; never created
/// directly. Handles are equal if they refer to the same region.
#[pyclass(
    name = "Region",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyRegion {
    /// A region exists before its geometry is built, so it refers to the scope that its builder
    /// shares with all its regions.
    pub scope: Arc<RegionScope>,
    pub id: RegionId,
    /// Empty if the region has no name.
    pub name: String,
}

impl PyRegion {
    /// The region `id` of `geometry`. It has to exist.
    pub fn of(geometry: &Arc<Geometry>, id: RegionId) -> Self {
        Self {
            scope: Arc::new(RegionScope {
                geometry: OnceLock::from(geometry.clone()),
            }),
            id,
            name: geometry.region_name(id).to_owned(),
        }
    }

    fn built_geometry(&self) -> PyResult<&Arc<Geometry>> {
        self.scope.geometry.get().ok_or_else(|| {
            simulation_error(format!(
                "Region {} is not built yet; call build() first.",
                id_and_name(self.id, &self.name)
            ))
        })
    }
}

#[pymethods]
impl PyRegion {
    // Nothing can change a region.
    fn __deepcopy__(slf: Py<Self>, _memo: &Bound<'_, PyAny>) -> Py<Self> {
        slf
    }

    /// Numeric id of the region in its geometry.
    #[getter]
    fn id(&self) -> usize {
        self.id.0
    }

    /// Name of the region; empty if it has none.
    #[getter]
    fn name(&self) -> &str {
        &self.name
    }

    /// The location ``(x, y)`` in this region.
    ///
    /// Raises:
    ///     SimulationError: If the geometry is not built yet, or ``(x, y)`` does not
    ///         lie in this region.
    fn at(&self, x: Arg<f64>, y: Arg<f64>) -> PyResult<PyLocation> {
        let geometry = self.built_geometry()?;
        let location = call(|| geometry.get_location(Point::new(x.0, y.0), self.id))?;
        Ok(PyLocation::new(location, geometry))
    }

    /// The 2D polygon of this region as given to the builder, projected onto
    /// ``(x, y)`` for connectors.
    ///
    /// Raises:
    ///     SimulationError: If the geometry is not built yet.
    fn polygon(&self) -> PyResult<PyPolygon2d> {
        let geometry = self.built_geometry()?;
        call(|| geometry.polygon(self.id).cloned()).map(PyPolygon2d)
    }

    fn __eq__(&self, other: &Self) -> bool {
        if self.id != other.id {
            return false;
        }
        match (self.scope.geometry.get(), other.scope.geometry.get()) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            _ => Arc::ptr_eq(&self.scope, &other.scope),
        }
    }

    fn __hash__(&self) -> u64 {
        self.id.0 as u64
    }

    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        let name = repr(&self.name, py)?;
        Ok(format!("Region(id={}, name={name})", self.id))
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyRegion>(m, &[])
}
