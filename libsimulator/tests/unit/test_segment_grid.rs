// SPDX-License-Identifier: LGPL-3.0-or-later
use std::collections::BTreeSet;

use simulator::{
    geometry::segment_grid::{CELL_EXTEND, Cell, SegmentGrid, cells_from_line_segment},
    kernel::Point,
    line_segment::LineSegment,
};

use crate::geometry_fixtures::{Xy, edge};

/// A single vertical wall from (0,0) to (0,10).
fn single_vertical_wall() -> SegmentGrid {
    SegmentGrid::new(vec![edge((0., 0.), (0., 10.))])
}

#[test]
fn intersects_any_detects_a_crossing_segment() {
    assert!(single_vertical_wall().intersects_any(edge((-1., 5.), (1., 5.))));
}

#[test]
fn intersects_any_rejects_a_far_away_segment() {
    assert!(!single_vertical_wall().intersects_any(edge((5., 5.), (7., 5.))));
}

#[test]
fn intersects_any_rejects_a_near_but_parallel_segment() {
    // Shares grid cells with the wall but never crosses it.
    assert!(!single_vertical_wall().intersects_any(edge((1., 0.), (1., 10.))));
}

fn count_in_distance(grid: &SegmentGrid, distance: f64, x: f64, y: f64) -> usize {
    grid.line_segments_in_distance_to(distance, Point::new(x, y))
        .count()
}

#[test]
fn distance_query_returns_segments_within_range() {
    // Perpendicular distance from (1,5) to the wall is 1.
    assert_eq!(count_in_distance(&single_vertical_wall(), 2., 1., 5.), 1);
}

#[test]
fn distance_query_excludes_segments_out_of_range() {
    // Perpendicular distance from (3,3) to the wall is 3.
    assert_eq!(count_in_distance(&single_vertical_wall(), 2., 3., 3.), 0);
}

#[test]
fn distance_query_growing_radius_picks_up_parallel_segments_one_by_one() {
    // Two parallel diagonals (direction (1,1)); p sits between them, closer to A.
    // dist(p, A) = sqrt(0.5) ~= 0.707, dist(p, B) = sqrt(4.5) ~= 2.121.
    let grid = SegmentGrid::new(vec![
        edge((0., 0.), (10., 10.)), // A
        edge((0., 4.), (10., 14.)), // B
    ]);
    assert_eq!(count_in_distance(&grid, 0.5, 5., 6.), 0); // below both
    assert_eq!(count_in_distance(&grid, 1.0, 5., 6.), 1); // reaches A only
    assert_eq!(count_in_distance(&grid, 3.0, 5., 6.), 2); // reaches both
}

#[test]
fn distance_query_measures_to_the_segment_not_its_infinite_line() {
    // Checks with a point along "continuation" of the line segment: collinear, 3 past the (10,0)
    // endpoint.
    let grid = SegmentGrid::new(vec![edge((0., 0.), (10., 0.))]);
    assert_eq!(count_in_distance(&grid, 2., 13., 0.), 0); // 3 > 2
    assert_eq!(count_in_distance(&grid, 4., 13., 0.), 1); // 3 <= 4
}

#[test]
fn approx_distance_query_returns_candidates_nearby() {
    let grid = single_vertical_wall();
    let nearby = grid.line_segments_in_approx_distance_to(Point::new(1., 5.));
    assert!(!nearby.is_empty());
}

#[test]
fn approx_distance_query_is_empty_far_away() {
    let grid = single_vertical_wall();
    let nearby = grid.line_segments_in_approx_distance_to(Point::new(100., 100.));
    assert!(nearby.is_empty());
}

#[test]
fn empty_grid_answers_all_queries_empty() {
    let grid = SegmentGrid::new(Vec::new());
    assert!(!grid.intersects_any(edge((-1., 5.), (1., 5.))));
    assert_eq!(count_in_distance(&grid, 10., 0., 0.), 0);
    let nearby = grid.line_segments_in_approx_distance_to(Point::ORIGIN);
    assert!(nearby.is_empty());
}

#[test]
fn cell_adjacency() {
    let origin = Cell { x: 0, y: 0 };
    let extend = i64::from(CELL_EXTEND);
    for i in -2..=2_i64 {
        for j in -2..=2_i64 {
            let neighbour = Cell {
                x: i * extend,
                y: j * extend,
            };
            // Only the direct neighbours: neither the cell itself nor the ones at its corners.
            let expected = i.abs() + j.abs() == 1;
            assert_eq!(origin.is_n4_adjacent(neighbour), expected, "{i} {j}");
            assert_eq!(neighbour.is_n4_adjacent(origin), expected, "{i} {j}");
        }
    }
}

#[test]
fn cells_from_ls() {
    type Case = (Xy, Xy, &'static [(i64, i64)]);
    let cases: &[Case] = &[
        ((0., 0.), (0., 0.), &[(0, 0)]),
        ((1., 0.), (0., 0.), &[(0, 0)]),
        ((0., 1.), (0., 0.), &[(0, 0)]),
        ((0., 0.), (1., 1.), &[(0, 0)]),
        ((1., 3.), (11., 5.), &[(0, 0), (4, 0), (4, 4), (8, 4)]),
        ((-3., 0.), (6., 0.), &[(-4, 0), (0, 0), (4, 0)]),
        ((0., 0.), (-7., -7.), &[(-8, -8), (0, 0), (-4, -4)]),
        ((0., 0.), (7., 7.), &[(0, 0), (4, 4)]),
        ((1., 1.), (3., 4.), &[(0, 0), (0, 4)]),
        ((1., 1.), (7., 5.), &[(0, 0), (4, 0), (4, 4)]),
        ((1., 1.), (5., 7.), &[(0, 0), (0, 4), (4, 4)]),
        (
            (4., 12.),
            (8., 0.),
            &[(4, 12), (4, 8), (4, 4), (4, 0), (8, 0)],
        ),
        ((0., 0.), (0., 8.), &[(0, 0), (0, 4), (0, 8)]),
        ((0., 0.), (8., 0.), &[(0, 0), (4, 0), (8, 0)]),
    ];
    for &(p1, p2, cells) in cases {
        let expected: BTreeSet<Cell> = cells.iter().map(|&(x, y)| Cell { x, y }).collect();
        assert_eq!(cells_from_line_segment(edge(p1, p2)), expected);
        assert_eq!(cells_from_line_segment(edge(p2, p1)), expected);
    }
}

/// The grid of the closed ring of segments through `corners`, the way a polygon boundary arrives.
fn ring_grid(corners: &[Xy]) -> SegmentGrid {
    let successors = corners.iter().cycle().skip(1);
    SegmentGrid::new(
        corners
            .iter()
            .zip(successors)
            .map(|(&p, &q)| edge(p, q))
            .collect(),
    )
}

/// Asserts that the approximate query gives `expected`, in any order, from each of `cells`.
#[track_caller]
fn assert_near_cells(grid: &SegmentGrid, cells: &[(i64, i64)], expected: &[LineSegment]) {
    for &(x, y) in cells {
        let nearby = grid.line_segments_in_approx_distance_to(Point::new(x as f64, y as f64));
        assert_eq!(nearby.len(), expected.len(), "({x}, {y}): {nearby:?}");
        for segment in expected {
            assert!(nearby.contains(segment), "({x}, {y}): {nearby:?}");
        }
    }
}

/// `(x, y)` and the eight cells around it.
fn cells_around(x: i64, y: i64) -> Vec<(i64, i64)> {
    let extend = i64::from(CELL_EXTEND);
    let offsets = [-extend, 0, extend];
    offsets
        .iter()
        .flat_map(|dx| offsets.map(|dy| (x + dx, y + dy)))
        .collect()
}

const SQUARE: [Xy; 4] = [(1., 1.), (3., 1.), (3., 3.), (1., 3.)];

#[test]
fn inside_single_cell() {
    let grid = ring_grid(&SQUARE);
    assert_near_cells(&grid, &[(2, 2)], grid.segments());
}

#[test]
fn outside_in_range() {
    let grid = ring_grid(&SQUARE);
    assert_near_cells(&grid, &cells_around(0, 0), grid.segments());
}

const LONG_DIAGONAL_RECTANGLE: [Xy; 4] = [(-11., -13.), (5., 11.), (6., 10.), (-10., -14.)];

#[test]
fn far_cells_outside() {
    let cells = [
        (-16, -4),
        (-16, 0),
        (-16, 4),
        (-16, 8),
        (-16, 12),
        (-12, 4),
        (-12, 8),
        (-12, 12),
        (-8, 8),
        (-8, 12),
        (-4, -20),
        (0, -16),
        (4, -20),
        (4, -16),
        (4, -12),
        (4, -8),
        (8, -20),
        (8, -16),
        (8, -12),
        (8, -8),
        (8, -4),
    ];
    assert_near_cells(&ring_grid(&LONG_DIAGONAL_RECTANGLE), &cells, &[]);
}

#[test]
fn cells_at_bottom_left() {
    let grid = ring_grid(&LONG_DIAGONAL_RECTANGLE);
    let &[left, _, right, bottom] = grid.segments() else {
        unreachable!()
    };
    assert_near_cells(&grid, &cells_around(-12, -16), &[left, right, bottom]);
}

#[test]
fn cells_at_top_right() {
    let grid = ring_grid(&LONG_DIAGONAL_RECTANGLE);
    let &[left, top, right, _] = grid.segments() else {
        unreachable!()
    };
    assert_near_cells(&grid, &cells_around(4, 8), &[left, top, right]);
}

#[test]
fn cells_with_one_ls_left() {
    let grid = ring_grid(&LONG_DIAGONAL_RECTANGLE);
    assert_near_cells(&grid, &[(-12, 0), (-4, 12)], &[grid.segments()[0]]);
}

#[test]
fn cells_with_one_ls_right() {
    let grid = ring_grid(&LONG_DIAGONAL_RECTANGLE);
    assert_near_cells(&grid, &[(0, -12), (8, 0)], &[grid.segments()[2]]);
}

#[test]
fn cells_with_two_ls_middle() {
    let grid = ring_grid(&LONG_DIAGONAL_RECTANGLE);
    let cells = [
        (-16, -8),
        (-12, -8),
        (-12, -4),
        (-8, -8),
        (-8, -4),
        (-8, 0),
        (-8, 4),
        (-4, -16),
        (-4, -12),
        (-4, -8),
        (-4, -4),
        (-4, 0),
        (-4, 4),
        (-4, 8),
        (0, -8),
        (0, -4),
        (0, 0),
        (4, -4),
        (4, 0),
    ];
    let &[left, _, right, _] = grid.segments() else {
        unreachable!()
    };
    assert_near_cells(&grid, &cells, &[left, right]);
}

#[test]
fn long_walls_on_a_grid_line_touch_every_cell() {
    let length = 150 * i64::from(CELL_EXTEND);
    let along = || (0..=150).map(|i| i * i64::from(CELL_EXTEND));
    let vertical: BTreeSet<Cell> = along().map(|y| Cell { x: 40, y }).collect();
    let horizontal: BTreeSet<Cell> = along().map(|x| Cell { x, y: 40 }).collect();
    let end = length as f64;
    assert_eq!(
        cells_from_line_segment(edge((40., 0.), (40., end))),
        vertical
    );
    assert_eq!(
        cells_from_line_segment(edge((0., 40.), (end, 40.))),
        horizontal
    );
}
