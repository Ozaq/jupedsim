// SPDX-License-Identifier: LGPL-3.0-or-later
//! The C++ suite also has static_asserts that points and vectors cannot be mixed up, which the
//! type system covers here, and `CgalAccessorsExposeStorage`, which has no counterpart.
use simulator::{
    kernel::{Point, Vector, at_offset, midpoint, offset_from_origin},
    line_segment::LineSegment,
};

fn v(x: f64, y: f64) -> Vector {
    Vector::new(x, y)
}

fn p(x: f64, y: f64) -> Point {
    Point::new(x, y)
}

#[test]
fn is_unit_length() {
    assert!(v(1., 0.).is_unit_length());
    assert!(v(-1., 0.).is_unit_length());
    assert!(v(0., -1.).is_unit_length());
    assert!(v(0., 1.).is_unit_length());
    assert!(v(1., 1.).normalized().is_unit_length());
    assert!(!v(-1., -1.).is_unit_length());
}

#[test]
fn normalized_of_zero_is_zero() {
    assert_eq!(v(0., 0.).normalized(), v(0., 0.));
    assert_eq!(v(0., 0.).norm_and_normalized(), (0.0, v(0., 0.)));
}

#[test]
fn norm_and_normalized() {
    assert_eq!(v(3., 4.).norm_and_normalized(), (5.0, v(0.6, 0.8)));
}

#[test]
fn guarded_division_by_zero_or_negative_returns_operand_unchanged() {
    assert_eq!(v(1., 2.).guarded_division(0.0).unwrap(), v(1., 2.));
    assert_eq!(v(1., 2.).guarded_division(-2.0).unwrap(), v(1., 2.));
    assert_eq!(v(1., 2.).guarded_division(2.0).unwrap(), v(0.5, 1.0));
}

#[test]
fn rotate() {
    assert_eq!(v(1., 2.).rotate(0.0, 1.0), v(-2., 1.));
    assert_eq!(v(1., 2.).rotate90_deg(), v(-2., 1.));
}

#[test]
fn ellipse_coordinates_round_trip() {
    let center = p(2., 3.);
    let (s, c) = 0.5_f64.sin_cos();
    let local = p(5., -1.).transform_to_ellipse_coordinates(center, c, s);
    let world = local.transform_to_cartesian_coordinates(center, c, s);
    assert!((world.x - 5.0).abs() < 1e-12);
    assert!((world.y + 1.0).abs() < 1e-12);
}

#[test]
fn order_is_lexicographic() {
    assert!(p(1., 9.) < p(2., 0.));
    assert!(p(1., 0.) < p(1., 1.));
    assert!(p(1., 1.) >= p(1., 1.));
}

#[test]
fn is_zero_length() {
    assert!(v(1e-7, -1e-7).is_zero_length());
    assert!(!v(1e-5, 0.).is_zero_length());
}

#[test]
fn typed_arithmetic() {
    let offset = p(3., 4.) - p(1., 1.);
    assert_eq!(offset, v(2., 3.));
    assert_eq!(p(1., 1.) + offset, p(3., 4.));
    assert_eq!(p(3., 4.) - offset, p(1., 1.));
}

#[test]
fn frames_and_midpoint() {
    assert_eq!(offset_from_origin(p(1., 2.)), v(1., 2.));
    assert_eq!(at_offset(v(1., 2.)), p(1., 2.));
    assert_eq!(midpoint(p(0., 0.), p(2., 4.)), p(1., 2.));
}

#[test]
fn defaults_are_zero() {
    assert_eq!(Point::default(), p(0., 0.));
    assert_eq!(Vector::default(), v(0., 0.));
    assert_eq!(LineSegment::default().p1, p(0., 0.));
    assert_eq!(LineSegment::default().p2, p(0., 0.));
}

#[test]
fn sign_of_zero_is_preserved() {
    let zero = v(0., 0.);
    assert!((-zero).x.is_sign_negative());
    assert!((-zero).y.is_sign_negative());
    assert!((Vector::default() - zero).x.is_sign_positive());
    assert!((Vector::default() - zero).y.is_sign_positive());
}
