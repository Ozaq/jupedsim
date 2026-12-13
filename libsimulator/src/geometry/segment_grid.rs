// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    cmp::Ordering,
    collections::{BTreeSet, HashMap},
    hash::{BuildHasherDefault, Hasher},
};

use crate::{
    aabb::Aabb,
    geometric_functions::intersects,
    kernel::{Point, Vector, midpoint},
    line_segment::LineSegment,
};

/// Cells are defined on the intervals [min.x, min.x + extend), [min.y, min.y + extend).
pub const CELL_EXTEND: i32 = 4;

const EXTEND: f64 = CELL_EXTEND as f64;

/// Encodes a cell in the geometry grid: its lower left corner. Cells are always aligned to multiples
/// of [`CELL_EXTEND`]. Cells are defined in world coordinates NOT indices.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Cell {
    pub x: i64,
    pub y: i64,
}

impl Cell {
    /// The cell `p` lies in. NaN lies in a cell far away from everything.
    pub fn containing(p: Point) -> Self {
        let lower_end = |coordinate: f64| {
            if coordinate.is_nan() {
                i64::MIN
            } else {
                ((coordinate / EXTEND).floor() * EXTEND) as i64
            }
        };
        Self {
            x: lower_end(p.x),
            y: lower_end(p.y),
        }
    }

    /// Checks if two cells are N4 neighbors: Is it one of the 4 non-diagonal surrounding cells?
    pub fn is_n4_adjacent(self, other: Self) -> bool {
        let extend = u64::from(CELL_EXTEND.unsigned_abs());
        let dx = self.x.abs_diff(other.x) / extend;
        let dy = self.y.abs_diff(other.y) / extend;
        matches!((dx, dy), (1, 0) | (0, 1))
    }
}

/// Hashes small integers. Looking up a cell must not cost more than testing what lies in it, and
/// nobody chooses cells to collide.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct IntegerHasher(u64);

impl Hasher for IntegerHasher {
    fn finish(&self) -> u64 {
        // The map takes its bucket from the lower bits, which the multiplication mixes least.
        self.0 ^ (self.0 >> 32)
    }

    fn write(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.write_u64(u64::from(byte));
        }
    }

    fn write_u32(&mut self, value: u32) {
        self.write_u64(u64::from(value));
    }

    fn write_i64(&mut self, value: i64) {
        self.write_u64(value.cast_unsigned());
    }

    fn write_u64(&mut self, value: u64) {
        // 2^64 divided by the golden ratio.
        self.0 = (self.0.rotate_left(5) ^ value).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }
}

pub(super) type IntegerHashMap<K, V> = HashMap<K, V, BuildHasherDefault<IntegerHasher>>;

/// Creates all cells that are touched by the line segment.
pub fn cells_from_line_segment(ls: LineSegment) -> BTreeSet<Cell> {
    let everywhere = Aabb {
        xmin: f64::NEG_INFINITY,
        xmax: f64::INFINITY,
        ymin: f64::NEG_INFINITY,
        ymax: f64::INFINITY,
    };
    let mut cells = BTreeSet::new();
    any_cell(ls, &everywhere, |cell| {
        cells.insert(cell);
        false
    });
    cells
}

/// Whether `predicate` holds for a cell that is touched by the line segment. Cells may be visited
/// more than once. Those that do not overlap `bounds` may be skipped, so that the costs are limited
/// for segments that go far beyond.
fn any_cell(ls: LineSegment, bounds: &Aabb, mut predicate: impl FnMut(Cell) -> bool) -> bool {
    let first = Cell::containing(ls.p1);
    if predicate(first) {
        return true;
    }
    let last = Cell::containing(ls.p2);
    if first == last {
        return false;
    }
    if predicate(last) {
        return true;
    }
    if first.is_n4_adjacent(last) {
        return false;
    }
    // Between two intersections with grid lines, the segment stays within one cell.
    grid_line_intersections(ls, bounds)
        .windows(2)
        .any(|pair| predicate(Cell::containing(midpoint(pair[0], pair[1]))))
}

/// Where the segment intersects the grid lines, sorted. Contains everything up to one cell away from
/// `bounds`.
fn grid_line_intersections(ls: LineSegment, bounds: &Aabb) -> Vec<Point> {
    let to_multiple = |x: f64| (x / EXTEND).ceil() * EXTEND;
    let grid_lines = |min: f64, max: f64, lower: f64, upper: f64| {
        let first = to_multiple(if min < lower { lower } else { min });
        let last = if upper < max { upper } else { max };
        std::iter::successors(Some(first), |x| Some(x + EXTEND)).take_while(move |&x| x <= last)
    };
    let segment_bounds = Aabb::new(ls.p1, ls.p2);
    let reach = Vector::new(2.0 * EXTEND, 2.0 * EXTEND);
    let window = Aabb::new(bounds.bottom_left() - reach, bounds.top_right() + reach);
    let along = ls.p2 - ls.p1;

    let mut intersections = Vec::new();
    // A segment on a grid line has no single intersection with it.
    if along.x != 0.0 {
        for x in grid_lines(
            segment_bounds.xmin,
            segment_bounds.xmax,
            window.xmin,
            window.xmax,
        ) {
            let fact = (x - ls.p1.x) / along.x;
            intersections.push(Point::new(x, ls.p1.y + fact * along.y));
        }
    }
    if along.y != 0.0 {
        for y in grid_lines(
            segment_bounds.ymin,
            segment_bounds.ymax,
            window.ymin,
            window.ymax,
        ) {
            let fact = (y - ls.p1.y) / along.y;
            intersections.push(Point::new(ls.p1.x + fact * along.x, y));
        }
    }
    intersections.retain(|&p| window.inside(p));
    // None of them is NaN any more.
    intersections.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));
    intersections
}

/// Spatial grid over a set of line segments (like walls or seams).
#[derive(Clone, Debug, Default)]
pub struct SegmentGrid {
    segments: Vec<LineSegment>,
    bounds: Aabb,
    grid: IntegerHashMap<Cell, Vec<LineSegment>>,
    approximate_grid: IntegerHashMap<Cell, Vec<LineSegment>>,
}

impl SegmentGrid {
    /// Smallest radius for which the approximate query is meaningful (the grid cell size).
    pub const MIN_APPROX_RADIUS: f64 = EXTEND;

    pub fn new(segments: Vec<LineSegment>) -> Self {
        let mut grid: IntegerHashMap<Cell, Vec<LineSegment>> = HashMap::default();
        let mut approximate_grid = HashMap::default();
        for &segment in &segments {
            for cell in cells_from_line_segment(segment) {
                let members = grid.entry(cell).or_default();
                if !members.contains(&segment) {
                    members.push(segment);
                }
            }
            insert_into_approximate_grid(&mut approximate_grid, segment);
        }
        let bounds =
            Aabb::from_points(segments.iter().flat_map(|s| [s.p1, s.p2])).unwrap_or_default();
        Self {
            segments,
            bounds,
            grid,
            approximate_grid,
        }
    }

    /// All indexed segments.
    pub fn segments(&self) -> &[LineSegment] {
        &self.segments
    }

    /// All line segments <= `distance` away from `p`, in the order they were given.
    pub fn line_segments_in_distance_to(
        &self,
        distance: f64,
        p: Point,
    ) -> impl Iterator<Item = LineSegment> {
        self.segments
            .iter()
            .copied()
            .filter(move |segment| segment.dist_to(p) <= distance)
    }

    /// The line segments that may be within [`Self::MIN_APPROX_RADIUS`] of `p`.
    pub fn line_segments_in_approx_distance_to(&self, p: Point) -> &[LineSegment] {
        self.approximate_grid
            .get(&Cell::containing(p))
            .map_or(&[], Vec::as_slice)
    }

    /// Whether any indexed segment intersects `line_segment`.
    pub fn intersects_any(&self, line_segment: LineSegment) -> bool {
        if self.segments.is_empty() {
            return false;
        }
        any_cell(line_segment, &self.bounds, |cell| {
            self.grid.get(&cell).is_some_and(|candidates| {
                candidates
                    .iter()
                    .any(|&candidate| intersects(line_segment, candidate))
            })
        })
    }
}

/// Cell membership and the search radius are computed from the inflated bounds of a segment.
fn search_bounds(ls: LineSegment, radius: f64) -> Aabb {
    let bounds = Aabb::new(ls.p1, ls.p2);
    let extend = Vector::new(radius, radius);
    Aabb::new(bounds.bottom_left() - extend, bounds.top_right() + extend)
}

fn insert_into_approximate_grid(
    grid: &mut IntegerHashMap<Cell, Vec<LineSegment>>,
    segment: LineSegment,
) {
    const SEARCH_RADIUS: f64 = 4.0;
    const STEP: usize = CELL_EXTEND as usize;
    let bounds = search_bounds(segment, SEARCH_RADIUS);
    let bottom_left = Cell::containing(bounds.bottom_left());
    let top_right = Cell::containing(bounds.top_right());

    for x in (bottom_left.x..=top_right.x).step_by(STEP) {
        for y in (bottom_left.y..=top_right.y).step_by(STEP) {
            let corner = Point::new(x as f64, y as f64);
            let reach = Vector::new(SEARCH_RADIUS, SEARCH_RADIUS);
            let opposite = Vector::new(SEARCH_RADIUS + EXTEND, SEARCH_RADIUS + EXTEND);
            let cell_with_search_radius = Aabb::new(corner - reach, corner + opposite);
            if cell_with_search_radius.intersects(segment) {
                grid.entry(Cell { x, y }).or_default().push(segment);
            }
        }
    }
}
