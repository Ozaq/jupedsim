// SPDX-License-Identifier: LGPL-3.0-or-later
//! `interior_point` on generated polygons: it ends, and what it gives lies inside.
//!
//! The generator runs from a fixed seed. Wider search:
//!
//! ```sh
//! PROPTEST_CASES=200000 PROPTEST_RNG_SEED=$RANDOM cargo test --release -p floorfield --test interior_point
//! ```
use std::{sync::mpsc, thread, time::Duration};

use floorfield::{Point2d, Ring, geometry};
use geo::{Contains, Intersects, Point, Polygon};
use proptest::{
    prelude::*,
    test_runner::{Config, RngSeed},
};

fn config(cases: u32) -> Config {
    let mut config = Config::default();
    if std::env::var_os("PROPTEST_CASES").is_none() {
        config.cases = cases;
    }
    if std::env::var_os("PROPTEST_RNG_SEED").is_none() {
        config.rng_seed = RngSeed::Fixed(0x4a75_5065_6453_696d);
    }
    // The seed is enough to repeat a run, and the files would end up in the repository.
    config.failure_persistence = None;
    config
}

/// The point, or what went wrong: a panic, or no end after 20 s. A thread that does not end keeps
/// running.
fn interior_point(polygon: Polygon<f64>) -> Result<[f64; 2], String> {
    let (sender, receiver) = mpsc::channel();
    let worker = thread::spawn(move || {
        sender.send(geometry::interior_point(&polygon)).ok();
    });
    match receiver.recv_timeout(Duration::from_secs(20)) {
        Ok(point) => Ok(point),
        Err(mpsc::RecvTimeoutError::Timeout) => Err("no result after 20 s".to_owned()),
        Err(mpsc::RecvTimeoutError::Disconnected) => Err(format!("panic: {:?}", worker.join())),
    }
}

fn ring(points: &[(f64, f64)]) -> Ring {
    Ring {
        points: points.iter().map(|&(x, y)| Point2d { x, y }).collect(),
    }
}

/// Coordinates of the kind that made `geo` fail: fractions of a meter with all their digits,
/// zeros of either sign, and values that are exact in binary.
fn fractions() -> impl Strategy<Value = f64> {
    prop_oneof![
        4 => 0.0..1.0,
        2 => (0_i32..=64).prop_map(|k| f64::from(k) / 64.0),
        1 => Just(0.0),
        1 => Just(-0.0),
        1 => -50.0..50.0,
    ]
}

/// Corners of a polygon without holes that is simple by construction: between two polylines that
/// go from left to right and do not touch, one lies above the other.
fn monotone_corners() -> impl Strategy<Value = Vec<(f64, f64)>> {
    (
        prop::collection::btree_set(-20_i32..=20, 2..8),
        prop::collection::vec((-12_i32..=12, 1_i32..=10), 8),
        prop::sample::select(vec![0.125, 1.0, 1e-3, 37.5]),
        -50.0..50.0_f64,
    )
        .prop_map(|(columns, heights, scale, offset)| {
            let at =
                |x: i32, y: i32| (f64::from(x) * scale + offset, f64::from(y) * scale - offset);
            let corners: Vec<_> = columns.into_iter().zip(heights).collect();
            let lower = corners.iter().map(|&(x, (low, _))| at(x, low));
            let upper = corners
                .iter()
                .rev()
                .map(|&(x, (low, gap))| at(x, low + gap));
            lower.chain(upper).collect()
        })
}

fn is_strictly_inside(polygon: &Polygon<f64>, [x, y]: [f64; 2]) -> bool {
    polygon.contains(&Point::new(x, y))
}

proptest! {
    #![proptest_config(config(3_000))]

    /// Triangles are where `geo` hung or panicked.
    #[test]
    fn a_triangle_gets_a_point_inside(corners in prop::collection::vec((fractions(), fractions()), 3)) {
        let polygon = geometry::polygon(&ring(&corners), &[]);
        let [x, y] = interior_point(polygon.clone()).map_err(TestCaseError::fail)?;
        prop_assert!(x.is_finite() && y.is_finite());
        // Three corners on a line enclose nothing, and the point may be one of them.
        let is_flat = {
            let [a, b, c] = [corners[0], corners[1], corners[2]];
            (b.0 - a.0) * (c.1 - a.1) == (c.0 - a.0) * (b.1 - a.1)
        };
        if is_flat {
            prop_assert!(polygon.intersects(&Point::new(x, y)));
        } else {
            prop_assert!(is_strictly_inside(&polygon, [x, y]), "({x}, {y}) is not inside");
        }
    }

    #[test]
    fn a_polygon_gets_a_point_inside(corners in monotone_corners()) {
        let polygon = geometry::polygon(&ring(&corners), &[]);
        let point = interior_point(polygon.clone()).map_err(TestCaseError::fail)?;
        prop_assert!(is_strictly_inside(&polygon, point), "{point:?} is not inside");
    }

    /// Holes are clockwise squares on a lattice, and do not touch each other or the boundary.
    #[test]
    fn a_point_is_not_in_a_hole(
        width in 4_i32..14,
        height in 4_i32..14,
        scale in prop::sample::select(vec![0.125, 1.0, 1e-3, 37.5]),
        holes in prop::collection::btree_set((0_i32..6, 0_i32..6), 0..6),
    ) {
        let corner = |x: i32, y: i32| (f64::from(x) * scale, f64::from(y) * scale);
        let outer = ring(&[corner(0, 0), corner(width, 0), corner(width, height), corner(0, height)]);
        // Each hole is the middle of a 2 x 2 block, so that holes keep apart.
        let holes: Vec<Ring> = holes
            .into_iter()
            .filter(|&(x, y)| 2 * x + 3 < width && 2 * y + 3 < height)
            .map(|(x, y)| {
                let (x, y) = (2 * x + 1, 2 * y + 1);
                ring(&[corner(x, y), corner(x, y + 1), corner(x + 1, y + 1), corner(x + 1, y)])
            })
            .collect();
        let polygon = geometry::polygon(&outer, &holes);
        let point = interior_point(polygon.clone()).map_err(TestCaseError::fail)?;
        prop_assert!(is_strictly_inside(&polygon, point), "{point:?} is not inside");
    }
}
