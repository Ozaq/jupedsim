// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use std::collections::{BTreeSet, HashMap};

use crate::{kernel::Point, line_segment::LineSegment};

/// Cells are defined on the intervals [min.x, min.x + extend), [min.y, min.y + extend).
pub const CELL_EXTEND: i32 = 4;

/// Encodes a cell in the geometry grid: its lower left corner. Cells are always aligned to multiples
/// of [`CELL_EXTEND`]. Cells are defined in world coordinates NOT indices.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Cell {
    pub x: i64,
    pub y: i64,
}

impl Cell {
    /// The cell `p` lies in.
    pub fn containing(p: Point) -> Self {
        todo!()
    }

    /// Checks if two cells are N4 neighbors: Is it one of the 4 non-diagonal surrounding cells?
    pub fn is_n4_adjacent(self, other: Self) -> bool {
        todo!()
    }
}

/// Creates all cells that are touched by the line segment.
pub fn cells_from_line_segment(ls: LineSegment) -> BTreeSet<Cell> {
    todo!()
}

/// Spatial grid over a set of line segments (like walls or seams).
#[derive(Clone, Debug, Default)]
pub struct SegmentGrid {
    segments: Vec<LineSegment>,
    /// Sorted and without duplicates, as the C++ keeps them in a `std::set`.
    grid: HashMap<Cell, Vec<LineSegment>>,
    approximate_grid: HashMap<Cell, Vec<LineSegment>>,
}

impl SegmentGrid {
    /// Smallest radius for which the approximate query is meaningful (the grid cell size).
    pub const MIN_APPROX_RADIUS: f64 = CELL_EXTEND as f64;

    pub fn new(segments: Vec<LineSegment>) -> Self {
        todo!()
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
        todo!()
    }

    /// Whether any indexed segment intersects `line_segment`.
    pub fn intersects_any(&self, line_segment: LineSegment) -> bool {
        todo!()
    }
}
