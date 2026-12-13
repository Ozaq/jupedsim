// SPDX-License-Identifier: LGPL-3.0-or-later
//! Floor fields with optional user-defined speed fields.
//!
//! The geometry and the walkable part of it are considered immutable.
//! The default speed field is created per region and marks walkable areas
//! and obstacles. Additionally, a term is added that expresses pedestrians'
//! tendency to avoid getting too close to walls.
//! This default field can be overwritten by the user, for example to encode
//! local information like a higher density, fire or smoke.
//!
//! A `MultiRegionFloorfield` owns one grid and one default speed field per
//! region of a `RegionGraph`, joined along seams. A single walkable polygon is
//! the special case of a graph with one region and no seams. The input types
//! are plain structs; they are checked once, when a field is
//! built from them. Destinations are registered up front; each is solved on
//! first use with the Fast Sweeping Method and kept until a speed field it is
//! solved with changes; it is then solved again on its next query.

#![forbid(unsafe_code)]
#![warn(clippy::unwrap_used)]

pub mod fsm;
pub mod geometry;
pub mod multi_region;
pub mod region_graph;

use std::fmt;

use multi_region::{MultiRegionError, MultiRegionFloorfield};

/// A region, as its index in [`RegionGraph::regions`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct RegionId(pub usize);

impl fmt::Display for RegionId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(&self.0, f)
    }
}

/// A destination of a [`MultiRegionFloorfield`]. They are numbered in the order
/// in which they are added.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DestinationId(pub usize);

impl fmt::Display for DestinationId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(&self.0, f)
    }
}

/// 2-D point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point2d {
    pub x: f64,
    pub y: f64,
}

/// A closed polygon ring, its vertices in order; the closing vertex is not
/// repeated.
#[derive(Clone, Debug, PartialEq)]
pub struct Ring {
    pub points: Vec<Point2d>,
}

/// One walkable region: a polygon with holes. Boundaries run
/// counterclockwise, holes clockwise, so the region lies left of every
/// edge.
#[derive(Clone, Debug, PartialEq)]
pub struct Region {
    pub outer: Ring,
    pub holes: Vec<Ring>,
}

impl Region {
    /// The outer boundary, then the holes.
    pub fn rings(&self) -> impl Iterator<Item = &Ring> {
        std::iter::once(&self.outer).chain(&self.holes)
    }
}

/// An edge of a region: the one from point `index` of a ring to the next
/// point, where the first point follows the last one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct RingEdge {
    /// 0 is the outer boundary, k is hole k - 1.
    pub ring: usize,
    pub index: usize,
}

/// Region `from` opens into region `to` through `edge`, one of its own. Every
/// seam is given in both directions. Seam edges are portals; all other edges
/// are walls.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Seam {
    pub from: RegionId,
    pub to: RegionId,
    pub edge: RingEdge,
}

/// Regions and the seams joining them: the input of a multi-region floor
/// field, laid out like the region graph of the simulator's geometry.
/// One graph can back several fields.
#[derive(Clone, Debug, PartialEq)]
pub struct RegionGraph {
    pub regions: Vec<Region>,
    pub seams: Vec<Seam>,
}

/// The part of an area destination lying in one region: a polygon
/// without holes.
#[derive(Clone, Debug, PartialEq)]
pub struct AreaPiece {
    pub region: RegionId,
    pub outer: Ring,
}

/// Metadata/placement of a region grid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridInfo {
    pub origin_x: f64,
    pub origin_y: f64,
    pub width: u32,
    pub height: u32,
    pub cell_size: f64,
}

/// Access to a field per region, in f64. Speeds and travel times are stored as
/// f32.
impl MultiRegionFloorfield {
    /// Where `region`'s grid lies; `region_travel_times` is row-major on it.
    pub fn region_grid(&self, region: RegionId) -> Result<GridInfo, MultiRegionError> {
        let g = self.grid(region)?;
        Ok(GridInfo {
            origin_x: g.origin[0],
            origin_y: g.origin[1],
            width: g.width,
            height: g.height,
            cell_size: g.cell_size,
        })
    }

    /// The speed field of `region` used by every destination without an
    /// override there, row-major: positive on walkable cells, 0 on all
    /// others. Which cells are walkable is fixed by the geometry.
    pub fn region_default_speed(&self, region: RegionId) -> Result<Vec<f64>, MultiRegionError> {
        Ok(widen(self.default_speed(region)?))
    }

    /// Replace the default speed field of `region`: one value per cell,
    /// row-major, finite and positive on walkable cells; values on other
    /// cells are ignored. Destinations using it are solved again on their
    /// next query.
    pub fn set_region_default_speed(
        &mut self,
        region: RegionId,
        values: &[f64],
    ) -> Result<(), MultiRegionError> {
        self.set_default_speed(region, &narrow(values))
    }

    /// The speed field used to solve this `region` for this destination `dest`.
    /// If a custom speed field has been set it is returned otherwise the default field is returned.
    pub fn region_speed(
        &self,
        region: RegionId,
        dest: DestinationId,
    ) -> Result<Vec<f64>, MultiRegionError> {
        Ok(widen(self.speed(region, dest)?))
    }

    /// Whether `dest` has a custom speed field in `region`.
    pub fn region_has_speed_override(
        &self,
        region: RegionId,
        dest: DestinationId,
    ) -> Result<bool, MultiRegionError> {
        self.has_speed_override(region, dest)
    }

    /// Solve `dest` with `values` in `region` instead of the default
    /// speed field; same rules for `values` as the default. Other
    /// destinations are not affected.
    pub fn set_region_speed_override(
        &mut self,
        region: RegionId,
        dest: DestinationId,
        values: &[f64],
    ) -> Result<(), MultiRegionError> {
        self.set_speed_override(region, dest, &narrow(values))
    }

    /// Solve `dest` with the default speed field of `region` again.
    pub fn clear_region_speed_override(
        &mut self,
        region: RegionId,
        dest: DestinationId,
    ) -> Result<(), MultiRegionError> {
        self.clear_speed_override(region, dest)
    }

    /// Whether `region_direction` and `region_travel_time` find a cell for `p`,
    /// a point of `region`: they fail with "not walkable" where this is
    /// false, and only there.
    pub fn region_can_route_from(&self, region: RegionId, p: Point2d) -> bool {
        self.can_route_from(region, p.x, p.y)
    }

    /// Which way to walk from `p` in `region` towards `dest`: a unit
    /// vector downhill, or the zero vector inside an area destination
    /// (inside a point destination's cell: towards the point, zero exactly
    /// on it). Fails where `p` is not routable. Solves the destination on
    /// first use. The caller tracks which region
    /// a moving agent is in, also across seams (the geometry does).
    pub fn region_direction(
        &mut self,
        region: RegionId,
        p: Point2d,
        dest: DestinationId,
    ) -> Result<Point2d, MultiRegionError> {
        let (x, y) = self.direction(region, p.x, p.y, dest)?;
        Ok(Point2d { x, y })
    }

    /// Travel time from `p` in `region` to `dest`: zero inside it. Solves
    /// the destination on first use.
    pub fn region_travel_time(
        &mut self,
        region: RegionId,
        p: Point2d,
        dest: DestinationId,
    ) -> Result<f64, MultiRegionError> {
        self.travel_time(region, p.x, p.y, dest).map(f64::from)
    }

    /// Travel time to `dest` for every cell of `region`'s grid, infinite on
    /// obstacles. Solves the destination on first use.
    pub fn region_travel_times(
        &mut self,
        region: RegionId,
        dest: DestinationId,
    ) -> Result<Vec<f64>, MultiRegionError> {
        Ok(widen(&self.travel_times(region, dest)?))
    }

    /// The walking direction to `dest` at the centre of every cell of
    /// `region`'s grid, as `region_direction` gives it there; NaN where
    /// `region_travel_times` is infinite. Solves the destination on first
    /// use.
    pub fn region_directions(
        &mut self,
        region: RegionId,
        dest: DestinationId,
    ) -> Result<Vec<Point2d>, MultiRegionError> {
        Ok(self
            .directions(region, dest)?
            .into_iter()
            .map(|(x, y)| Point2d { x, y })
            .collect())
    }
}

/// Speeds and travel times are stored as f32 and handed out as f64.
fn widen(values: &[f32]) -> Vec<f64> {
    values.iter().map(|&v| f64::from(v)).collect()
}

/// A speed outside the f32 range becomes infinite or 0, which
/// `checked_speed` rejects.
fn narrow(values: &[f64]) -> Vec<f32> {
    values.iter().map(|&v| v as f32).collect()
}

#[cfg(test)]
pub(crate) mod test_support {
    //! Building input structs in tests.
    use super::*;

    pub const R0: RegionId = RegionId(0);
    pub const R1: RegionId = RegionId(1);
    pub const R2: RegionId = RegionId(2);
    pub const R3: RegionId = RegionId(3);

    pub fn ring(xy: &[f64]) -> Ring {
        Ring {
            points: xy
                .as_chunks::<2>()
                .0
                .iter()
                .map(|&[x, y]| Point2d { x, y })
                .collect(),
        }
    }

    /// Axis-aligned rectangle, counterclockwise from (x0, y0). Edges: 0
    /// bottom, 1 right, 2 top, 3 left.
    pub fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Ring {
        ring(&[x0, y0, x1, y0, x1, y1, x0, y1])
    }

    /// A region without holes.
    pub fn region(outer: Ring) -> Region {
        Region {
            outer,
            holes: Vec::new(),
        }
    }

    pub fn edge(ring: usize, index: usize) -> RingEdge {
        RingEdge { ring, index }
    }

    /// Regions `a` and `b` joined through outer edges `edge_a` and `edge_b`:
    /// the seam in both directions.
    pub fn join(a: usize, edge_a: usize, b: usize, edge_b: usize) -> [Seam; 2] {
        let (a, b) = (RegionId(a), RegionId(b));
        [
            Seam {
                from: a,
                to: b,
                edge: edge(0, edge_a),
            },
            Seam {
                from: b,
                to: a,
                edge: edge(0, edge_b),
            },
        ]
    }

    pub fn piece(region: RegionId, outer: Ring) -> AreaPiece {
        AreaPiece { region, outer }
    }
}

#[cfg(test)]
mod tests {
    use super::multi_region::FieldSettings;
    use super::test_support::*;
    use super::*;

    fn floorfield(
        graph: &RegionGraph,
        cell_size: f64,
        wall_influence_radius: f64,
    ) -> Result<MultiRegionFloorfield, MultiRegionError> {
        let settings = FieldSettings {
            cell_size,
            wall_influence_radius,
        };
        MultiRegionFloorfield::new(graph, &settings)
    }

    fn pt(x: f64, y: f64) -> Point2d {
        Point2d { x, y }
    }

    /// Travel time at a world point in `region`.
    fn tt_at(ff: &MultiRegionFloorfield, tt: &[f64], region: RegionId, x: f64, y: f64) -> f64 {
        let g = ff.grid(region).unwrap();
        let [col, row] = g.cell_of(x, y);
        tt[row as usize * g.width as usize + col as usize]
    }

    /// A single walkable polygon is a graph with one region and no seams.
    fn room() -> MultiRegionFloorfield {
        // 20 x 10 room, 0.25 m cells.
        let graph = RegionGraph {
            regions: vec![region(rect(0.0, 0.0, 20.0, 10.0))],
            seams: vec![],
        };
        floorfield(&graph, 0.25, 0.5).unwrap()
    }

    #[test]
    fn single_region_routes_from_the_room_not_from_far_outside() {
        let ff = room();
        assert!(ff.region_can_route_from(R0, pt(10.0, 5.0)));
        assert!(!ff.region_can_route_from(R0, pt(-1.0, 5.0)));
        assert!(!ff.region_can_route_from(R0, pt(25.0, 5.0)));
    }

    #[test]
    fn single_region_travel_time_grows_with_distance_from_the_exit() {
        let mut ff = room();
        let exit = ff.add_point_destination(R0, 0.5, 5.0).unwrap();
        let tt = ff.region_travel_times(R0, exit).unwrap();
        let at = |x: f64, y: f64| tt_at(&ff, &tt, R0, x, y);
        assert!(at(5.0, 5.0) < at(10.0, 5.0));
        assert!(at(10.0, 5.0) < at(19.0, 5.0));
    }

    #[test]
    fn single_region_direction_is_a_unit_vector_toward_the_exit() {
        let mut ff = room();
        let exit = ff.add_point_destination(R0, 0.5, 5.0).unwrap();
        let d = ff.region_direction(R0, pt(15.0, 5.0), exit).unwrap();
        assert!((d.x.hypot(d.y) - 1.0).abs() < 1e-12, "unit length: {d:?}");
        assert!(
            d.x < -0.99,
            "should point toward the exit at x=0.5, got {d:?}"
        );
    }

    #[test]
    fn region_directions_match_the_direction_at_each_cell_centre() {
        let mut ff = room();
        let exit = ff.add_point_destination(R0, 0.5, 5.0).unwrap();
        let tt = ff.region_travel_times(R0, exit).unwrap();
        let dirs = ff.region_directions(R0, exit).unwrap();
        let grid = *ff.grid(R0).unwrap();
        assert_eq!(dirs.len(), tt.len());
        for (cell, (d, t)) in (0u32..).zip(dirs.iter().zip(&tt)) {
            if t.is_finite() {
                let (x, y) = grid.cell_center(cell);
                let at = ff.region_direction(R0, pt(x, y), exit).unwrap();
                let off = (d.x - at.x).hypot(d.y - at.y);
                assert!(off < 1e-12, "cell {cell}: {d:?} vs {at:?}");
            } else {
                assert!(d.x.is_nan() && d.y.is_nan(), "cell {cell}: {d:?}");
            }
        }
    }

    #[test]
    fn single_region_directions_lead_to_the_exit() {
        let mut ff = room();
        let exit = ff.add_point_destination(R0, 0.5, 5.0).unwrap();
        let tt = ff.region_travel_times(R0, exit).unwrap();
        // One region: following the directions needs no region tracking.
        // Steps of one cell length, until the exit's cell (travel time 0).
        let (mut x, mut y) = (18.0, 5.0);
        let mut steps = 0;
        while tt_at(&ff, &tt, R0, x, y) > 0.0 && steps < 1000 {
            let d = ff.region_direction(R0, pt(x, y), exit).unwrap();
            (x, y) = (x + 0.25 * d.x, y + 0.25 * d.y);
            steps += 1;
        }
        assert!(steps > 2, "expected several steps");
        assert!(
            (x - 0.5).hypot(y - 5.0) <= 0.25,
            "should end at the exit, got ({x}, {y})"
        );
    }

    /// Two rooms side by side, joined along x = 5; the second room has a
    /// 1 x 1 hole.
    #[test]
    fn graph_with_a_seam_and_a_hole_backs_a_field() {
        let mut east = region(rect(5., 0., 10., 4.));
        east.holes.push(ring(&[7., 1., 7., 2., 8., 2., 8., 1.]));
        let graph = RegionGraph {
            regions: vec![region(rect(0., 0., 5., 4.)), east],
            seams: join(0, 1, 1, 3).to_vec(),
        };

        let mut ff = floorfield(&graph, 0.25, 0.5).unwrap();
        assert!(ff.seam_pair_count(0) > 0 && ff.seam_pair_count(1) > 0);
        assert!(ff.region_can_route_from(R1, pt(9.0, 3.0)));

        let dest = ff.add_point_destination(R1, 9.5, 3.5).unwrap();
        let tt = ff.region_travel_times(R0, dest).unwrap();
        assert!(
            tt_at(&ff, &tt, R0, 1.0, 1.0).is_finite(),
            "the field reaches across the seam"
        );
        let d = ff.region_direction(R0, pt(1.0, 1.0), dest).unwrap();
        assert!(d.x > 0.0, "heads towards the seam");
    }
}
