// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{geometry::segment_grid::SegmentGrid, kernel::Point};

use crate::geometry_fixtures::edge;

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
fn empty_grid_answers_all_queries_empty() {
    let grid = SegmentGrid::new(Vec::new());
    assert!(!grid.intersects_any(edge((-1., 5.), (1., 5.))));
    assert_eq!(count_in_distance(&grid, 10., 0., 0.), 0);
}

/// On the line between two columns of the grid, and through its rows.
#[test]
fn intersects_any_detects_a_way_that_ends_on_a_long_wall() {
    for (end, way) in [((0., -46.5), (-24., 0.)), ((-46.5, 0.), (0., -24.))] {
        let grid = SegmentGrid::new(vec![edge((0., 0.), end)]);
        let on_wall = if end.0 == 0. { (0., -4.) } else { (-4., 0.) };
        assert!(grid.intersects_any(edge(way, on_wall)), "{end:?}");
    }
}

/// The slope of such a way is infinite, although it is not vertical.
#[test]
fn intersects_any_detects_a_wall_across_a_way_that_is_almost_vertical() {
    let grid = SegmentGrid::new(vec![edge((-24., -8.), (28., -4.))]);
    for width in [0., 5e-324, 1e-300, 1e-20, 1e-6] {
        for start in [-width, width] {
            let way = edge((start, -32.), (0., 4.));
            assert!(grid.intersects_any(way), "{start}");
        }
    }
}
