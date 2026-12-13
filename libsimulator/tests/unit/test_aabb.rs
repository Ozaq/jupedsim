// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    Error,
    aabb::Aabb,
    kernel::{Point, Vector},
    line_segment::LineSegment,
};

fn p(x: f64, y: f64) -> Point {
    Point::new(x, y)
}

fn aabb(a: (f64, f64), b: (f64, f64)) -> Aabb {
    Aabb::new(p(a.0, a.1), p(b.0, b.1))
}

fn segment(a: (f64, f64), b: (f64, f64)) -> LineSegment {
    LineSegment::new(p(a.0, a.1), p(b.0, b.1))
}

#[test]
fn can_construct_from_vector() {
    let aabb = Aabb::from_points([p(0., 0.), p(1., 1.), p(-1., -1.)]).unwrap();
    assert_eq!(aabb.xmin, -1.0);
    assert_eq!(aabb.xmax, 1.0);
    assert_eq!(aabb.ymin, -1.0);
    assert_eq!(aabb.ymax, 1.0);
}

#[test]
fn cannot_construct_from_empty_vector() {
    let error = Aabb::from_points([]).unwrap_err();
    assert!(matches!(error, Error::Internal(_)));
    assert_eq!(error.to_string(), "Cannot create a AABB from zero points");
}

#[test]
fn can_construct_from_positive_points() {
    let aabb = aabb((0.0, 0.0), (1.0, 1.0));
    assert_eq!(aabb.xmin, 0.0);
    assert_eq!(aabb.xmax, 1.0);
    assert_eq!(aabb.ymin, 0.0);
    assert_eq!(aabb.ymax, 1.0);
}

#[test]
fn can_construct_from_negative_points() {
    let aabb = aabb((-10.0, -1.0), (-4.0, -5.0));
    assert_eq!(aabb.xmin, -10.0);
    assert_eq!(aabb.xmax, -4.0);
    assert_eq!(aabb.ymin, -5.0);
    assert_eq!(aabb.ymax, -1.0);
}

#[test]
fn can_construct_from_points() {
    let aabb = aabb((-2.0, 1.0), (3.0, -5.0));
    assert_eq!(aabb.xmin, -2.0);
    assert_eq!(aabb.xmax, 3.0);
    assert_eq!(aabb.ymin, -5.0);
    assert_eq!(aabb.ymax, 1.0);
}

#[test]
fn inside_point_is_inside() {
    let aabb = aabb((0.0, 0.0), (1.0, 1.0));
    assert!(aabb.inside(p(0.5, 0.5)));
}

#[test]
fn point_on_boundary_is_inside() {
    let aabb = aabb((0.0, 0.0), (1.0, 1.0));
    assert!(aabb.inside(p(0.0, 0.5)));
    assert!(aabb.inside(p(0.5, 0.0)));
    assert!(aabb.inside(p(1.0, 0.5)));
    assert!(aabb.inside(p(0.5, 1.0)));
}

#[test]
fn corners_are_inside() {
    let aabb = aabb((0.0, 0.0), (1.0, 1.0));
    assert!(aabb.inside(p(0.0, 0.0)));
    assert!(aabb.inside(p(1.0, 0.0)));
    assert!(aabb.inside(p(0.0, 1.0)));
    assert!(aabb.inside(p(1.0, 1.0)));
}

#[test]
fn non_overlapping_do_not_overlap() {
    let a = aabb((0.0, 0.0), (1.0, 1.0));
    let b = aabb((2.0, 0.0), (3.0, 1.0));
    assert!(!a.overlap(&b));
    assert!(!b.overlap(&a));
}

#[test]
fn overlapping_do_overlap() {
    let a = aabb((0.0, 0.0), (1.0, 1.0));
    let b = aabb((0.5, 0.0), (1.5, 1.0));
    assert!(a.overlap(&b));
    assert!(b.overlap(&a));
}

#[test]
fn overlapping_on_corner_do_overlap() {
    let a = aabb((0.0, 0.0), (1.0, 1.0));
    let b = aabb((1.0, 1.0), (2.0, 2.0));
    assert!(a.overlap(&b));
    assert!(b.overlap(&a));
}

#[test]
fn overlapping_sides_do_overlap() {
    let a = aabb((0.0, 0.0), (1.0, 1.0));
    let b = aabb((1.0, 0.0), (2.0, 2.0));
    assert!(a.overlap(&b));
    assert!(b.overlap(&a));
}

#[test]
fn intersects_diagonal() {
    let a = aabb((3.0, 2.0), (6.0, 4.0));
    let l = segment((3.0, 2.0), (6.0, 4.0));
    assert!(a.intersects(l));
}

#[test]
fn intersects_diagonal_inverted() {
    let a = aabb((3.0, 2.0), (6.0, 4.0));
    let l = segment((6.0, 4.0), (3.0, 2.0));
    assert!(a.intersects(l));
}

#[test]
fn intersects_parallel_to_axis() {
    let a = aabb((-1.0, -1.0), (1.0, 1.0));
    let l1 = segment((-1.0, -1.0), (-1.0, 1.0));
    assert!(a.intersects(l1));
    let l2 = segment((-1.0, 1.0), (1.0, 1.0));
    assert!(a.intersects(l2));
    let l3 = segment((1.0, 1.0), (1.0, -1.0));
    assert!(a.intersects(l3));
    let l4 = segment((1.0, -1.0), (-1.0, -1.0));
    assert!(a.intersects(l4));
}

#[test]
fn intersects_touches_corner() {
    let a = aabb((-1.0, -1.0), (1.0, 1.0));
    let l1 = segment((-1.0, -1.0), (-2.0, -2.0));
    assert!(a.intersects(l1));
    let l2 = segment((-1.0, 1.0), (-2.0, 2.0));
    assert!(a.intersects(l2));
    let l3 = segment((1.0, 1.0), (2.0, 2.0));
    assert!(a.intersects(l3));
    let l4 = segment((1.0, -1.0), (2.0, -2.0));
    assert!(a.intersects(l4));

    let l5 = segment((-2.0, 0.0), (0.0, -2.0));
    assert!(a.intersects(l5));
}

#[test]
fn intersects_touches_edge() {
    let a = aabb((-1.0, -1.0), (1.0, 1.0));
    let l1 = segment((-1.0, 0.0), (-2.0, 0.0));
    assert!(a.intersects(l1));
    let l2 = segment((0.0, 1.0), (0.0, 2.0));
    assert!(a.intersects(l2));
    let l3 = segment((1.0, 0.0), (2.0, 0.0));
    assert!(a.intersects(l3));
    let l4 = segment((0.0, -1.0), (0.0, -2.0));
    assert!(a.intersects(l4));
}

#[test]
fn intersects_partly_inside() {
    let a = aabb((-1.0, -1.0), (1.0, 1.0));
    let l = segment((0.0, 0.0), (-2.0, 3.0));
    assert!(a.intersects(l));
}

#[test]
fn intersects_completly_inside() {
    let a = aabb((-1.0, -1.0), (1.0, 1.0));
    let l = segment((-0.5, -0.5), (0.5, 0.5));
    assert!(a.intersects(l));
}

#[test]
fn does_not_intersect() {
    let a = aabb((-1.0, -1.0), (1.0, 1.0));

    let l1 = LineSegment::new(
        a.top_left() + Vector::new(0.0, 1.0),
        a.top_right() + Vector::new(0.0, 1.0),
    );
    assert!(!a.intersects(l1));

    let l2 = LineSegment::new(
        a.top_right() + Vector::new(1.0, 0.0),
        a.bottom_right() + Vector::new(1.0, 0.0),
    );
    assert!(!a.intersects(l2));

    let l3 = LineSegment::new(
        a.bottom_right() - Vector::new(0.0, 1.0),
        a.bottom_left() - Vector::new(0.0, 1.0),
    );
    assert!(!a.intersects(l3));

    let l4 = LineSegment::new(
        a.bottom_left() - Vector::new(1.0, 0.0),
        a.top_left() - Vector::new(1.0, 0.0),
    );
    assert!(!a.intersects(l4));
}
