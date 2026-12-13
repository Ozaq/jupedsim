// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    Error,
    kernel::Point,
    polygon::{PolyWithHoles, Polygon, as_wkt},
};

fn points<const N: usize>(corners: [(f64, f64); N]) -> [Point; N] {
    corners.map(|(x, y)| Point::new(x, y))
}

fn diamond() -> Polygon {
    Polygon::new(&points([(0., 0.), (1., 1.), (0., 2.), (-1., 1.)])).unwrap()
}

fn rejection<const N: usize>(corners: [(f64, f64); N]) -> String {
    let error = Polygon::new(&points(corners)).unwrap_err();
    assert!(matches!(error, Error::InvalidValue(_)), "{error:?}");
    error.to_string()
}

#[test]
fn point_is_inside() {
    assert!(diamond().is_inside(Point::new(0., 0.5)));
}

#[test]
fn point_is_inside_right_half() {
    assert!(diamond().is_inside(Point::new(-0.25, 0.5)));
}

#[test]
fn point_is_inside_left_half() {
    assert!(diamond().is_inside(Point::new(0.25, 0.5)));
}

#[test]
fn point_is_outside_right_of_first_line_segment_of_polygon() {
    assert!(!diamond().is_inside(Point::new(0.6, 0.5)));
}

#[test]
fn point_is_outside_left_of_last_line_segment_of_polygon() {
    assert!(!diamond().is_inside(Point::new(-0.6, 0.5)));
}

#[test]
fn point_is_outside_right_of_middle_line_segment_of_polygon() {
    assert!(!diamond().is_inside(Point::new(0.5, 1.6)));
}

#[test]
fn repeated_closing_point_is_dropped() {
    let open = Polygon::new(&points([(0., 0.), (1., 0.), (0., 1.)])).unwrap();
    let closed = Polygon::new(&points([(0., 0.), (1., 0.), (0., 1.), (0., 0.)])).unwrap();
    assert_eq!(closed, open);
}

#[test]
fn non_finite_coordinates_are_rejected() {
    for bad in [f64::INFINITY, f64::NAN] {
        assert_eq!(
            rejection([(0., 0.), (bad, 0.), (1., 1.), (0., 1.)]),
            "Polygon coordinates must be finite"
        );
    }
}

// Not in the C++ suite.

#[test]
fn invalid_rings_are_rejected() {
    assert_eq!(
        rejection([(0., 0.), (1., 0.), (0., 0.)]),
        "Polygon must have at least 3 points"
    );
    assert_eq!(
        rejection([(0., 0.), (1., 1.), (1., 0.), (0., 1.)]),
        "Polygon is not simple"
    );
}

#[test]
fn clockwise_ring_is_reversed_and_keeps_its_first_corner() {
    let polygon = Polygon::new(&points([(0., 0.), (0., 1.), (1., 1.), (1., 0.)])).unwrap();
    assert_eq!(
        polygon.ring()[..],
        points([(0., 0.), (1., 0.), (1., 1.), (0., 1.)])
    );
}

#[test]
fn convexity_centroid_and_circle() {
    assert!(diamond().is_convex());
    assert_eq!(diamond().containing_circle(), (Point::new(0., 1.), 1.0));
    let l_shape = points([(0., 0.), (2., 0.), (2., 1.), (1., 1.), (1., 2.), (0., 2.)]);
    assert!(!Polygon::new(&l_shape).unwrap().is_convex());
}

#[test]
fn well_known_text() {
    let polygon = PolyWithHoles {
        outer: points([(0., 0.), (9.5, 0.), (0., 1e16)]).to_vec(),
        holes: vec![points([(1., 1.), (1., 2.), (2., 1.)]).to_vec()],
    };
    assert_eq!(
        as_wkt(&polygon).unwrap(),
        "POLYGON ((0 0, 9.5 0, 0 1e+16, 0 0), (1 1, 1 2, 2 1, 1 1))"
    );
    let error = as_wkt(&PolyWithHoles::default()).unwrap_err();
    assert!(matches!(error, Error::Internal(_)));
    assert_eq!(error.to_string(), "Empty polygon.");
}
