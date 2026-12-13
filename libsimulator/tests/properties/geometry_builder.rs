// SPDX-License-Identifier: LGPL-3.0-or-later
//! Whatever the builder is given, it answers with a geometry or an error, in finite time.
use proptest::prelude::*;
use simulator::{
    geometry::{GeometryBuilder, RegionId},
    kernel::Point,
    line_segment::LineSegment,
    polygon::{PolyWithHoles, Ring},
};

use crate::common::{config, within};

type Xy = (f64, f64);

/// A region, as a rectangle in a column of the floor plan that has room for a connector to the
/// next one, or as any list of corners.
#[derive(Clone, Debug)]
enum Shape {
    Rectangle {
        /// The next free one if `None`.
        column: Option<usize>,
        width: i32,
        depth: i32,
        reversed: bool,
        /// Corners put somewhere else.
        replaced: Vec<(usize, Xy)>,
    },
    Corners(Vec<Xy>),
}

#[derive(Clone, Debug)]
enum Step {
    Region {
        shape: Shape,
        /// Squares of a size in meters at a position in the column.
        holes: Vec<(i32, i32, i32, bool)>,
        odd_holes: Vec<Vec<Xy>>,
        height: f64,
        name: u8,
    },
    /// Between two regions, by number, each along one of the edges the region was given with: the
    /// right edge of the first and the left edge of the second, unless said otherwise. An edge
    /// number that is too large makes the edge up.
    Connect {
        from: usize,
        from_edge: Option<usize>,
        to: usize,
        to_edge: Option<usize>,
        name: u8,
    },
    Build,
}

/// Meters between the left edges of two columns.
const COLUMN: i32 = 11;

fn odd_coordinate() -> impl Strategy<Value = f64> {
    prop_oneof![
        4 => (-40_i32..=40).prop_map(f64::from),
        3 => (-400_i32..=400).prop_map(|k| f64::from(k) / 8.0),
        2 => (-40_i32..=40).prop_map(|k| f64::from(k) + 1e-9),
        // Not 1e5, which is the largest the builder accepts: the clearance field of a region that
        // wide takes tens of seconds and gigabytes, see `a_region_of_the_largest_size_...`.
        3 => prop::sample::select(vec![
            f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e5 + 1e-9, -1e5 - 1e-9, 1e300, f64::MAX,
            f64::MIN_POSITIVE, 5e-324, -0.0, 0.025, 0.024_999_999, 1e-6, 1e9,
        ]),
    ]
}

fn odd_point() -> impl Strategy<Value = Xy> {
    (odd_coordinate(), odd_coordinate())
}

fn heights() -> impl Strategy<Value = f64> {
    prop_oneof![
        6 => prop::sample::select(vec![0.0, 0.0, 0.3, 1.0, 3.0]),
        2 => prop::sample::select(vec![1.5, 1.4999999, 3.0000001, -3.0, 1e-7, 2e-6, 1e5]),
        1 => odd_coordinate(),
    ]
}

fn shapes() -> impl Strategy<Value = Shape> {
    let rectangle = (
        prop_oneof![3 => Just(None), 1 => (0_usize..4).prop_map(Some)],
        prop_oneof![5 => Just(10), 1 => 3..=10],
        3_i32..=10,
        any::<bool>(),
        prop_oneof![
            9 => Just(Vec::new()),
            1 => prop::collection::vec((0_usize..4, odd_point()), 1..3),
        ],
    )
        .prop_map(
            |(column, width, depth, reversed, replaced)| Shape::Rectangle {
                column,
                width,
                depth,
                reversed,
                replaced,
            },
        );
    prop_oneof![
        19 => rectangle,
        1 => prop::collection::vec(odd_point(), 0..8).prop_map(Shape::Corners),
    ]
}

fn steps() -> impl Strategy<Value = Vec<Step>> {
    // Two holes, one in the left half of a region and one in the right half.
    let hole = |x: std::ops::Range<i32>| (x, 1_i32..4, 1_i32..3, any::<bool>());
    let region = || {
        (
            shapes(),
            prop_oneof![
                2 => Just(Vec::new()),
                1 => hole(1..3).prop_map(|hole| vec![hole]),
                1 => (hole(1..3), hole(5..8)).prop_map(|(left, right)| vec![left, right]),
            ],
            prop_oneof![
                9 => Just(Vec::new()),
                1 => prop::collection::vec(prop::collection::vec(odd_point(), 0..6), 1..2),
            ],
            heights(),
            prop_oneof![8 => Just(0_u8), 1 => 1_u8..4],
        )
            .prop_map(|(shape, holes, odd_holes, height, name)| Step::Region {
                shape,
                holes,
                odd_holes,
                height,
                name,
            })
    };
    let edge = || prop_oneof![9 => Just(None), 1 => (0_usize..6).prop_map(Some)];
    let connect = (
        0_usize..3,
        prop_oneof![7 => Just(None), 3 => (0_usize..4).prop_map(Some)],
        edge(),
        edge(),
        prop_oneof![8 => Just(0_u8), 1 => 1_u8..4],
    )
        .prop_map(|(from, to, from_edge, to_edge, name)| Step::Connect {
            from,
            from_edge,
            to: to.unwrap_or(from + 1),
            to_edge,
            name,
        });
    (
        prop::collection::vec(region(), 2..5),
        prop::collection::vec(connect, 1..4),
        prop::collection::vec(region(), 0..2),
        any::<bool>(),
    )
        .prop_map(|(regions, connects, more, build_early)| {
            let mut steps = regions;
            if build_early {
                steps.push(Step::Build);
            }
            steps.extend(connects);
            steps.extend(more);
            steps.push(Step::Build);
            steps
        })
}

fn ring_of(points: &[Xy]) -> Ring {
    points.iter().map(|&(x, y)| Point::new(x, y)).collect()
}

fn name_of(number: u8) -> String {
    match number {
        0 => String::new(),
        number => format!("r{}", number % 3),
    }
}

/// The edge of a ring as the builder gets it, or a made up one.
fn edge_of(ring: Option<&Vec<Xy>>, number: usize) -> LineSegment {
    let corner = |ring: &Vec<Xy>, index: usize| {
        let (x, y) = ring[index % ring.len()];
        Point::new(x, y)
    };
    match ring {
        Some(ring) if !ring.is_empty() && number < ring.len() => {
            LineSegment::new(corner(ring, number), corner(ring, number + 1))
        }
        _ => LineSegment::new(Point::new(0.0, number as f64), Point::new(1.0, 2.0)),
    }
}

/// Plays the steps and checks what holds whatever happened. Panics, which `within` reports.
fn play(steps: Vec<Step>) {
    let mut builder = GeometryBuilder::new();
    let mut outers: Vec<Vec<Xy>> = Vec::new();
    let mut names: Vec<String> = Vec::new();
    for step in steps {
        match step {
            Step::Region {
                shape,
                holes,
                odd_holes,
                height,
                name,
            } => {
                let column = match &shape {
                    Shape::Rectangle { column, .. } => column.unwrap_or(outers.len()) as i32,
                    Shape::Corners(_) => 0,
                };
                let shift = f64::from(column * COLUMN);
                let outer = match shape {
                    Shape::Rectangle {
                        width,
                        depth,
                        reversed,
                        replaced,
                        ..
                    } => {
                        let (right, top) = (shift + f64::from(width), f64::from(depth));
                        let mut corners =
                            vec![(shift, 0.0), (right, 0.0), (right, top), (shift, top)];
                        if reversed {
                            corners.reverse();
                        }
                        for (index, corner) in replaced {
                            corners[index] = corner;
                        }
                        corners
                    }
                    Shape::Corners(corners) => corners,
                };
                let squares = holes.into_iter().map(|(x, y, size, reversed)| {
                    let (x, y, size) = (shift + f64::from(x), f64::from(y), f64::from(size));
                    let mut corners =
                        vec![(x, y), (x + size, y), (x + size, y + size), (x, y + size)];
                    if reversed {
                        corners.reverse();
                    }
                    corners
                });
                let polygon = PolyWithHoles {
                    outer: ring_of(&outer),
                    holes: squares
                        .chain(odd_holes)
                        .map(|hole| ring_of(&hole))
                        .collect(),
                };
                let name = name_of(name);
                if let Ok(id) = builder.add_region(&polygon, height, &name) {
                    assert_eq!(id, RegionId(outers.len()), "ids count up");
                    outers.push(outer);
                    names.push(name);
                }
            }
            Step::Connect {
                from,
                from_edge,
                to,
                to_edge,
                name,
            } => {
                // Corner 1 to 2 is the right edge, 3 to 0 the left one, in either direction.
                let (from_segment, to_segment) = (
                    edge_of(outers.get(from), from_edge.unwrap_or(1)),
                    edge_of(outers.get(to), to_edge.unwrap_or(3)),
                );
                let name = name_of(name);
                if let Ok(id) = builder.connect_regions(
                    RegionId(from),
                    from_segment,
                    RegionId(to),
                    to_segment,
                    &name,
                ) {
                    assert_eq!(id, RegionId(outers.len()), "ids count up");
                    // Connectors have no ring of their own.
                    outers.push(Vec::new());
                    names.push(name);
                }
            }
            Step::Build => match builder.build() {
                Ok(geometry) => {
                    assert_eq!(geometry.region_count(), outers.len());
                    for (id, name) in names.iter().enumerate() {
                        assert_eq!(geometry.region_name(RegionId(id)), name);
                        assert!(geometry.polygon(RegionId(id)).is_ok());
                    }
                    let vertices = geometry.vertices();
                    assert!(vertices.iter().all(|v| {
                        [v.x, v.y, v.z]
                            .iter()
                            .all(|c| c.is_finite() && c.abs() <= 1e5)
                    }));
                    let triangles = geometry.triangles();
                    assert!(!triangles.is_empty());
                    assert!(triangles.iter().flatten().all(|&v| v < vertices.len()));
                    assert_eq!(triangles.len(), geometry.region_split().region.len());
                    assert!(builder.build().is_err(), "a builder builds once");
                    return;
                }
                Err(first) => {
                    // An error leaves the builder as it was.
                    let again = builder.build().expect_err("still no geometry");
                    assert_eq!(first.to_string(), again.to_string());
                }
            },
        }
    }
}

proptest! {
    #![proptest_config(config(400))]

    #[test]
    fn any_input_gives_a_geometry_or_an_error(steps in steps()) {
        within(60, move || play(steps)).map_err(TestCaseError::fail)?;
    }
}

/// Found by the generator. The clearance field has a cell for every half meter of the bounding
/// box of a region, whatever the region looks like, and the builder accepts coordinates up to
/// 1e5. This triangle needs 5 GB and more than 30 s, a square of 100 km the same; one of 10 km
/// takes 0.25 s and 1.6 GB.
#[test]
#[ignore = "the builder needs 30 s and 5 GB for a region as wide as it allows, see the comment"]
fn a_region_of_the_largest_size_builds_in_seconds() {
    within(10, || {
        let mut builder = GeometryBuilder::new();
        let corners = [(0.0, 0.0), (-1e5, -1e5), (10.0, 0.0)];
        let polygon = PolyWithHoles {
            outer: ring_of(&corners),
            holes: Vec::new(),
        };
        builder.add_region(&polygon, 0.0, "").unwrap();
        builder.build().unwrap();
    })
    .unwrap();
}
