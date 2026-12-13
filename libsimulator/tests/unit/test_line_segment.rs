// SPDX-License-Identifier: LGPL-3.0-or-later
use std::f64::consts::PI;

use simulator::{geometric_functions::intersects, kernel::Point, line_segment::LineSegment};

fn segment(a: (f64, f64), b: (f64, f64)) -> LineSegment {
    LineSegment::new(Point::new(a.0, a.1), Point::new(b.0, b.1))
}

#[test]
fn scalar_product() {
    for i in [-5., -4., -3., -2., -1., 1., 2., 3., 4.] {
        let p1 = Point::new(PI / i, PI * i);
        let p2 = Point::new(i, (PI / i).sin());
        let normal = LineSegment::new(p1, p2).normal_vec();
        assert!(normal.scalar_product(p2 - p1).abs() < 1.0e-12);
    }
}

#[test]
fn shortest_point() {
    let pa = Point::new(-2., 4.);
    let pb = Point::new(14., 9.);
    let l1 = LineSegment::new(pa, pb);
    let dpab = pa - pb;
    let mut i = -20.0;
    while i < 20.0 {
        if i == 0.0 {
            i = 0.5;
        }
        let p1 = Point::new(i, (PI / i).sin());
        let p2 = l1.shortest_point(p1);
        let lambda = (p1 - pb).scalar_product(dpab) / dpab.scalar_product(dpab);
        if lambda > 1.0 {
            assert_eq!(p2, pa);
        } else if lambda < 0.0 {
            assert_eq!(p2, pb);
        } else {
            assert!((p2 - p1).scalar_product(dpab).abs() < 1.0e-12);
        }
        i += 1.0;
    }
}

#[test]
fn dist_to() {
    let l1 = segment((-10., 2.), (10., 2.));
    for i in -10..11 {
        let i = f64::from(i);
        assert_eq!(l1.dist_to(Point::new(i, i)), (i - 2.0).abs());
    }
}

#[test]
fn same_line_segments_intersect() {
    let l = segment((0., 0.), (1., 6.));
    assert!(intersects(l, l));
}

#[test]
fn collinear_line_segments_touching_in_endpoints_intersect() {
    let l1 = segment((0., 0.), (0., 6.));
    let l2 = segment((0., 6.), (0., 8.));
    assert!(intersects(l1, l2));
}

#[test]
fn collinear_line_segments_not_touching_do_not_intersect() {
    let l1 = segment((0., 0.), (0., 6.));
    let l2 = segment((1., 0.), (1., 6.));
    assert!(!intersects(l1, l2));
}

#[test]
fn itersects_with_endpoints_touching_not_collinear() {
    let l1 = segment((-1., -1.), (1., 1.));
    let l2 = segment((1., 1.), (0., 0.));
    assert!(intersects(l1, l2));
}

#[test]
fn itersects_with_one_endpoint_touching_in_the_middle() {
    let l1 = segment((-1., -1.), (1., 1.));
    let l2 = segment((1., -1.), (0., 0.));
    assert!(intersects(l1, l2));
}

fn assert_strictly_less(a: LineSegment, b: LineSegment) {
    assert!(a < b);
    assert!(!(b < a));
    let same = a;
    assert!(!(a < same));
}

#[test]
fn operator_lt_case_a() {
    assert_strictly_less(segment((0., 0.), (1., 1.)), segment((1., 1.), (0., 0.)));
}

#[test]
fn operator_lt_case_b() {
    assert_strictly_less(segment((0., 0.), (2., 2.)), segment((1., 1.), (2., 2.)));
}

#[test]
fn operator_lt_case_c() {
    assert_strictly_less(segment((0., 0.), (1., 1.)), segment((0., 0.), (2., 2.)));
}
