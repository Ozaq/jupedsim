// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not in the C++ suite. The reference vectors compare many more cases to CGAL.
use simulator::{
    kernel::{Point, Point3},
    predicates::{Orientation, collinear, coplanar, orientation},
};

fn turn(p: (f64, f64), q: (f64, f64), r: (f64, f64)) -> Orientation {
    let point = |(x, y)| Point::new(x, y);
    orientation(point(p), point(q), point(r))
}

#[test]
fn orientation_is_exact() {
    use Orientation::*;
    assert_eq!(turn((0., 0.), (1., 0.), (2., 1.)), Counterclockwise);
    assert_eq!(turn((0., 0.), (1., 0.), (2., -1.)), Clockwise);
    assert_eq!(turn((0., 0.), (1., 0.), (2., 0.)), Collinear);
    // One bit off the diagonal.
    let off = 12.0 + 2.0 * f64::EPSILON * 8.0;
    assert_eq!(turn((0.5, 0.5), (12., 12.), (24., 24.)), Collinear);
    assert_eq!(turn((0.5, 0.5), (12., off), (24., 24.)), Clockwise);
    assert_eq!(turn((0.5, 0.5), (off, 12.), (24., 24.)), Counterclockwise);
}

#[test]
fn orientation_is_exact_where_products_underflow_or_overflow() {
    use Orientation::*;
    assert_eq!(turn((0., 0.), (1e-200, 0.), (0., 1e-200)), Counterclockwise);
    assert_eq!(turn((0., 0.), (1e200, 1e200), (2e200, 1e200)), Clockwise);
    assert_eq!(turn((0., 0.), (1e200, 1e-200), (2e200, 2e-200)), Collinear);
}

#[test]
fn points_in_space() {
    let p = |x, y, z| Point3 { x, y, z };
    let (a, b, c) = (p(0., 0., 0.), p(1., 0., 0.5), p(0., 1., 0.25));
    assert!(coplanar(a, b, c, p(1., 1., 0.75)));
    assert!(!coplanar(a, b, c, p(1., 1., 0.75 + f64::EPSILON)));
    assert!(!coplanar(
        a,
        p(1e-120, 0., 0.),
        p(0., 1e-120, 0.),
        p(0., 0., 1e-120)
    ));
    assert!(collinear(a, b, p(2., 0., 1.)));
    assert!(!collinear(a, b, p(2., 0., 1. + f64::EPSILON)));
    assert!(!collinear(a, b, c));
}

#[test]
fn nan_gives_what_cgal_gives() {
    use Orientation::*;
    let turn = |q: (f64, f64), r: (f64, f64)| {
        orientation(
            Point::new(0., 0.),
            Point::new(q.0, q.1),
            Point::new(r.0, r.1),
        )
    };
    let nan = f64::NAN;
    assert_eq!(turn((nan, 1.), (0., 1.)), Counterclockwise);
    assert_eq!(turn((0., 1.), (nan, 1.)), Collinear);
    assert_eq!(turn((1., nan), (1., 0.)), Clockwise);
    assert_eq!(turn((nan, nan), (0., 1.)), Counterclockwise);
}
