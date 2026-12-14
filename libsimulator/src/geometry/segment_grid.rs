// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    collections::HashMap,
    hash::{BuildHasherDefault, Hasher},
};

use crate::{
    aabb::Aabb,
    geometric_functions::intersects,
    kernel::{Point, distance},
    line_segment::LineSegment,
    mathematics::{clamp, max, min},
};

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

/// Width and height of a cell [m].
const CELL_SIZE: f64 = 4.0;

/// Segments count as being in all cells that are closer than this [m]. It is far more than the
/// rounding errors of the coordinates of a building, so that segments that meet always share a cell.
const MARGIN: f64 = 1e-6;

/// Column and row of a cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct Cell {
    x: i32,
    y: i32,
}

/// Whether `predicate` holds for a cell that `segment` is in. Leaves out cells beyond `bounds`.
fn any_cell(segment: LineSegment, bounds: &Aabb, mut predicate: impl FnMut(Cell) -> bool) -> bool {
    let cells = |start: f64, end: f64| {
        let cell_at = |coordinate: f64| (coordinate / CELL_SIZE).floor() as i32;
        cell_at(start - MARGIN)..=cell_at(end + MARGIN)
    };
    let (left, right) = if segment.p1.x <= segment.p2.x {
        (segment.p1, segment.p2)
    } else {
        (segment.p2, segment.p1)
    };
    let (bottom, top) = (min(left.y, right.y), max(left.y, right.y));

    let columns = cells(max(left.x, bounds.xmin), min(right.x, bounds.xmax));
    let rows = cells(max(bottom, bounds.ymin), min(top, bounds.ymax));
    // Not `==`: the slope of a way that is almost vertical can be too large for a number.
    let is_vertical = right.x - left.x < MARGIN;
    let has_few_rows = *rows.end() <= rows.start().saturating_add(1);
    if is_vertical || has_few_rows {
        // The box around the segment has hardly more cells than the segment.
        return columns
            .into_iter()
            .any(|x| rows.clone().any(|y| predicate(Cell { x, y })));
    }

    let slope = (right.y - left.y) / (right.x - left.x);
    let y_at = |x: f64| clamp(left.y + (x - left.x) * slope, bottom, top);
    columns.into_iter().any(|x| {
        let column_start = f64::from(x) * CELL_SIZE;
        let y1 = y_at(max(column_start - MARGIN, left.x));
        let y2 = y_at(min(column_start + CELL_SIZE + MARGIN, right.x));
        cells(max(min(y1, y2), bounds.ymin), min(max(y1, y2), bounds.ymax))
            .any(|y| predicate(Cell { x, y }))
    })
}

/// Line segments, like the walls of a region, in a grid that finds those that cross a way.
#[derive(Clone, Debug, Default)]
pub struct SegmentGrid {
    segments: Vec<LineSegment>,
    bounds: Aabb,
    grid: IntegerHashMap<Cell, Vec<LineSegment>>,
}

impl SegmentGrid {
    pub fn new(segments: Vec<LineSegment>) -> Self {
        let bounds =
            Aabb::from_points(segments.iter().flat_map(|s| [s.p1, s.p2])).unwrap_or_default();
        let mut grid: IntegerHashMap<Cell, Vec<LineSegment>> = HashMap::default();
        for &segment in &segments {
            any_cell(segment, &bounds, |cell| {
                grid.entry(cell).or_default().push(segment);
                false
            });
        }
        Self {
            segments,
            bounds,
            grid,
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

    /// Whether any indexed segment intersects `way`.
    pub fn intersects_any(&self, way: LineSegment) -> bool {
        /// On longer ways [m], rounding errors could exceed `MARGIN`.
        const MAX_LENGTH: f64 = 1e6;
        let is_crossed_by_way =
            |candidates: &Vec<LineSegment>| candidates.iter().any(|&s| intersects(way, s));
        if distance(way.p1, way.p2) < MAX_LENGTH {
            any_cell(way, &self.bounds, |cell| {
                self.grid.get(&cell).is_some_and(is_crossed_by_way)
            })
        } else {
            is_crossed_by_way(&self.segments)
        }
    }
}
