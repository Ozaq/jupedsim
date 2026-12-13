// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    error::Error,
    geometry::validation::{
        ClearancePoint, PolygonMesh, check_min_clearance, find_clearance_violation,
        normalise_and_validate_mesh,
    },
    kernel::{Point, Point3},
    surface_mesh::SurfaceMesh,
};

use crate::geometry_fixtures::{Random, ring};

fn point_3d(x: f64, y: f64, z: f64) -> Point3 {
    Point3 { x, y, z }
}

#[track_caller]
fn assert_clearance<P: ClearancePoint>(points: &[P], dist: f64, expected: bool) {
    let is_clear = check_min_clearance(points.iter().copied(), dist).unwrap();
    assert_eq!(is_clear, expected, "dist {dist}");
}

#[track_caller]
fn assert_rejected<P: ClearancePoint>(points: &[P], dist: f64) {
    let result = check_min_clearance(points.iter().copied(), dist);
    assert!(matches!(result, Err(Error::Internal(_))));
}

#[test]
fn triangulates_non_triangle_faces() {
    let mesh = PolygonMesh {
        vertices: vec![
            point_3d(0., 0., 0.),
            point_3d(10., 0., 0.),
            point_3d(10., 10., 0.),
            point_3d(0., 10., 0.),
        ],
        faces: vec![vec![0, 1, 2, 3]],
    };
    let surface = normalise_and_validate_mesh(&mesh).unwrap();
    assert_eq!(SurfaceMesh::new(&surface).unwrap().face_count(), 2);
}

#[test]
fn check_min_clearance_checks() {
    let two_points = ring(&[(1337., 1338.), (1338., 1337.)]);
    assert_clearance::<Point>(&[], 0.5, true);
    assert_clearance(&[Point::ORIGIN], 0.5, true);
    assert_clearance(&two_points, 1.75, false);
    assert_clearance(&two_points, 1., true);
}

#[test]
fn throws_on_invalid_dist() {
    assert_rejected::<Point>(&[], 0.);
    assert_rejected::<Point>(&[], -1.);
}

#[test]
fn duplicate_points() {
    assert_clearance(&ring(&[(1., 1.), (5., 5.), (1., 1.)]), 0.1, false);
}

#[test]
fn uses_z_for_3d_points() {
    // Same x and y, apart only in z.
    let points = [point_3d(2., 3., 0.), point_3d(2., 3., 1.)];
    assert_clearance(&points, 1., true);
    assert_clearance(&points, 1.5, false);
}

#[test]
fn works_on_iterators() {
    // Points 1 apart on a line, unsorted.
    let points = (0..10).map(|i| Point::new(f64::from((i * 7) % 10), 0.));
    assert!(check_min_clearance(points.clone(), 1.).unwrap());
    assert!(!check_min_clearance(points, 1.5).unwrap());
}

#[test]
fn works_on_mesh_points() {
    let points = [
        point_3d(0., 0., 0.),
        point_3d(0., 0., 3.),
        point_3d(4., 0., 0.),
    ];
    assert_clearance(&points, 3., true);
    assert_clearance(&points, 3.5, false);
}

#[test]
fn throws_on_non_finite_coordinates() {
    assert_rejected(&ring(&[(0., 0.), (f64::NAN, 0.)]), 1.);
    assert_rejected(&[point_3d(0., 0., f64::INFINITY)], 1.);
}

#[test]
fn negative_coordinates_across_cell_borders() {
    // Cells are floor(c / dist): -0.1 and 0.1 lie in neighbouring cells.
    let points = ring(&[(-0.1, -0.1), (0.1, 0.1)]);
    assert_clearance(&points, 1., false);
    assert_clearance(&points, 0.2, true);
}

fn brute_force_min_clearance<P: ClearancePoint>(points: &[P], dist: f64) -> bool {
    points.iter().enumerate().all(|(i, p)| {
        points[i + 1..].iter().all(|q| {
            let pairs = p.coordinates().into_iter().zip(q.coordinates());
            pairs.map(|(a, b)| (a - b) * (a - b)).sum::<f64>() >= dist * dist
        })
    })
}

#[test]
fn matches_brute_force_on_random_points() {
    let mut random = Random(42);
    let mut coordinate = || random.uniform(-20., 20.);
    for run in 0..200 {
        let count = 2 + run % 40;
        let dist = 0.5 + f64::from(run % 7);
        let points_2d: Vec<_> = (0..count)
            .map(|_| Point::new(coordinate(), coordinate()))
            .collect();
        let points_3d: Vec<_> = (0..count)
            .map(|_| point_3d(coordinate(), coordinate(), coordinate()))
            .collect();
        assert_clearance(
            &points_2d,
            dist,
            brute_force_min_clearance(&points_2d, dist),
        );
        assert_clearance(
            &points_3d,
            dist,
            brute_force_min_clearance(&points_3d, dist),
        );
    }
}

#[test]
fn reports_the_close_pair() {
    let points = ring(&[(0., 0.), (5., 5.), (5.01, 5.), (9., 9.)]);
    let find = |dist| find_clearance_violation(points.iter().copied(), dist).unwrap();
    assert_eq!(find(0.1), Some((points[1], points[2])));
    assert_eq!(find(0.001), None);
}
