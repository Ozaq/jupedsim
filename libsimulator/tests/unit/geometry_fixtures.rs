// SPDX-License-Identifier: LGPL-3.0-or-later
//! Shared geometries across tests. Decouples generation of geometry from usage.
#![allow(dead_code)]

use std::sync::Arc;

use simulator::{
    geometry::{Geometry, GeometryBuilder, RegionId},
    kernel::Point,
    line_segment::LineSegment,
    polygon::{PolyWithHoles, Ring},
};

pub type Xy = (f64, f64);

pub fn ring(points: &[Xy]) -> Ring {
    points.iter().map(|&(x, y)| Point::new(x, y)).collect()
}

pub fn edge((x1, y1): Xy, (x2, y2): Xy) -> LineSegment {
    LineSegment::new(Point::new(x1, y1), Point::new(x2, y2))
}

/// All rectangle corner points.
pub fn rectangle_points(lower_left: Xy, upper_right: Xy) -> Ring {
    ring(&[
        lower_left,
        (upper_right.0, lower_left.1),
        upper_right,
        (lower_left.0, upper_right.1),
    ])
}

fn without_holes(outer: Ring) -> PolyWithHoles {
    PolyWithHoles {
        outer,
        holes: Vec::new(),
    }
}

fn rectangle_region(lower_left: Xy, upper_right: Xy) -> PolyWithHoles {
    without_holes(rectangle_points(lower_left, upper_right))
}

/// A single region and its geometry.
pub struct SingleRoom {
    pub geometry: Arc<Geometry>,
    pub room_id: RegionId,
}

/// Flat polygon at z = 0.
pub fn from_polygon(outer: Ring, holes: Vec<Ring>) -> SingleRoom {
    let mut surface = GeometryBuilder::new();
    let room_id = surface
        .add_region(&PolyWithHoles { outer, holes }, 0.0, "")
        .unwrap();
    SingleRoom {
        room_id,
        geometry: surface.build().unwrap(),
    }
}

/// Flat rectangle at z = 0.
pub fn rectangle(lower_left: Xy, upper_right: Xy) -> SingleRoom {
    from_polygon(rectangle_points(lower_left, upper_right), Vec::new())
}

/// Flat rectangle with rectangular hole, z = 0.
pub fn rectangle_with_hole(
    lower_left: Xy,
    upper_right: Xy,
    hole_lower_left: Xy,
    hole_upper_right: Xy,
) -> SingleRoom {
    from_polygon(
        rectangle_points(lower_left, upper_right),
        vec![rectangle_points(hole_lower_left, hole_upper_right)],
    )
}

/// Two connected regions and their geometry.
/// By convention room_1 is the lower region and room_2 is the upper region, if two floors are
/// constructed.
pub struct TwoConnectedRegions {
    pub geometry: Arc<Geometry>,
    pub room_1: RegionId,
    pub room_2: RegionId,
    /// Connecting the two rooms.
    pub connector: RegionId,
}

/// Two flat regions, each given with its height and the edge the connector starts at.
fn two_connected_regions(
    (polygon_1, height_1, edge_1): (&PolyWithHoles, f64, LineSegment),
    (polygon_2, height_2, edge_2): (&PolyWithHoles, f64, LineSegment),
) -> TwoConnectedRegions {
    let mut surface = GeometryBuilder::new();
    let room_1 = surface.add_region(polygon_1, height_1, "").unwrap();
    let room_2 = surface.add_region(polygon_2, height_2, "").unwrap();
    let connector = surface
        .connect_regions(room_1, edge_1, room_2, edge_2, "")
        .unwrap();
    TwoConnectedRegions {
        geometry: surface.build().unwrap(),
        room_1,
        room_2,
        connector,
    }
}

/// Two rooms side by side, joined by a connector: seams at x = 10 and x = 11.
/// room_1: x in [0, 10], y in [0, 10], z = 0. room_2: x in [11, 21], y in [0, 10], z = 0.
pub fn two_rooms() -> TwoConnectedRegions {
    two_connected_regions(
        (
            &rectangle_region((0., 0.), (10., 10.)),
            0.0,
            edge((10., 0.), (10., 10.)),
        ),
        (
            &rectangle_region((11., 0.), (21., 10.)),
            0.0,
            edge((11., 0.), (11., 10.)),
        ),
    )
}

/// Ground floor (room_1, x in [0, 5], z = 0) and upper floor (room_2, x in [10, 15], z = 3) side by
/// side, joined by stairs (connector) rising 3 m over 5 m; y in [0, 5] throughout. Seams at x = 5
/// and x = 10.
pub fn floors_joined_by_stairs() -> TwoConnectedRegions {
    two_connected_regions(
        (
            &rectangle_region((0., 0.), (5., 5.)),
            0.0,
            edge((5., 0.), (5., 5.)),
        ),
        (
            &rectangle_region((10., 0.), (15., 5.)),
            3.0,
            edge((10., 0.), (10., 5.)),
        ),
    )
}

/// Two floors over the same 20 x 10 footprint, the ground floor at z = 0 (room_1) and the upper one
/// at z = `upper_height` (room_2), joined by a ramp in the middle (connector). The ramp climbs
/// along x in [6, 14], y in [4, 6], through an opening of that size in both floors: its foot on the
/// ground floor's opening edge at x = 6, its top on the upper floor's at x = 14.
/// Built from regions, so that areas are cut along their footprints.
pub fn stacked_floors_with_ramp(upper_height: f64) -> TwoConnectedRegions {
    let floor = PolyWithHoles {
        outer: rectangle_points((0., 0.), (20., 10.)),
        holes: vec![rectangle_points((6., 4.), (14., 6.))],
    };
    two_connected_regions(
        (&floor, 0.0, edge((6., 4.), (6., 6.))),
        (&floor, upper_height, edge((14., 4.), (14., 6.))),
    )
}

/// Two regions joined by way of a landing, and their geometry.
/// By convention room_1 is the lower region and room_2 is the upper region.
pub struct TwoConnectedRegionsWithLanding {
    pub geometry: Arc<Geometry>,
    pub room_1: RegionId,
    pub room_2: RegionId,
    pub landing: RegionId,
}

/// Ground floor (room_1) and upper floor (room_2) over the same 20 x 20 footprint, joined through a
/// stairwell by a U-stair: one flight up to a landing, one back to the upper floor.
pub fn u_stair() -> TwoConnectedRegionsWithLanding {
    // (8, 9) and (13, 9) split the stairwell sides so each flight has an edge of its own.
    let floor = PolyWithHoles {
        outer: rectangle_points((0., 0.), (20., 20.)),
        holes: vec![ring(&[
            (8., 6.),
            (14., 6.),
            (14., 12.),
            (8., 12.),
            (8., 9.),
        ])],
    };
    let landing = without_holes(ring(&[
        (13., 6.),
        (14., 6.),
        (14., 12.),
        (13., 12.),
        (13., 9.),
    ]));
    let mut surface = GeometryBuilder::new();
    let room_1 = surface.add_region(&floor, 0.0, "").unwrap();
    let room_2 = surface.add_region(&floor, 3.0, "").unwrap();
    let landing = surface.add_region(&landing, 1.5, "").unwrap();
    let (from, to) = (edge((8., 6.), (8., 9.)), edge((13., 6.), (13., 9.)));
    surface
        .connect_regions(room_1, from, landing, to, "")
        .unwrap();
    let (from, to) = (edge((13., 9.), (13., 12.)), edge((8., 9.), (8., 12.)));
    surface
        .connect_regions(landing, from, room_2, to, "")
        .unwrap();
    TwoConnectedRegionsWithLanding {
        geometry: surface.build().unwrap(),
        room_1,
        room_2,
        landing,
    }
}

/// A ramp (connector) over the rectangle from `lower_left` to `upper_right`, climbing along y from
/// z = 0 to `height`. A 1 m deep floor at either end (room_1 below, room_2 on top) gives it
/// something to connect.
pub fn ramp(lower_left: Xy, upper_right: Xy, height: f64) -> TwoConnectedRegions {
    let (left, bottom) = lower_left;
    let (right, top) = upper_right;
    two_connected_regions(
        (
            &rectangle_region((left, bottom - 1.0), (right, bottom)),
            0.0,
            edge(lower_left, (right, bottom)),
        ),
        (
            &rectangle_region((left, top), (right, top + 1.0)),
            height,
            edge((left, top), upper_right),
        ),
    )
}

/// A flat floor (room_1, y in [0, 10], z = 0) and a ramp (connector) rising away from it at 45 deg
/// (y in [10, 15], z up to 5), with a 1 m deep floor on top (room_2). The ramp reaches beyond the
/// floor rather than back over it, so the surface bends without folding: a seam at y = 10 to carry
/// a path across.
pub fn floor_with_ramp() -> TwoConnectedRegions {
    two_connected_regions(
        (
            &rectangle_region((0., 0.), (10., 10.)),
            0.0,
            edge((0., 10.), (10., 10.)),
        ),
        (
            &rectangle_region((0., 15.), (10., 16.)),
            5.0,
            edge((0., 15.), (10., 15.)),
        ),
    )
}

/// Two floors over the same footprint, the ground floor at z = 0 (room_1) and the upper one at
/// `floor_height` (room_2). Over the footprint nothing joins them. Only outside it, east of
/// `upper_right.0`, does a 1 m wide stair (connector) climb from the ground floor's east wall to an
/// arm of the upper floor that reaches round to meet it. The surface has to be connected.
pub fn stacked_floors(lower_left: Xy, upper_right: Xy, floor_height: f64) -> TwoConnectedRegions {
    const WIDTH: f64 = 1.0;
    let (left, bottom) = lower_left;
    let (right, top) = upper_right;
    let stair_top = right + 2.0 * floor_height;
    // (right, bottom + WIDTH) splits the east wall so the stair has an edge.
    let ground_floor = without_holes(ring(&[
        lower_left,
        (right, bottom),
        (right, bottom + WIDTH),
        upper_right,
        (left, top),
    ]));
    // The footprint, an arm east along its north side, and a column back down to the stair's top.
    let upper_floor = without_holes(ring(&[
        lower_left,
        (right, bottom),
        (right, top - WIDTH),
        (stair_top, top - WIDTH),
        (stair_top, bottom + WIDTH),
        (stair_top, bottom),
        (stair_top + WIDTH, bottom),
        (stair_top + WIDTH, top),
        (left, top),
    ]));
    two_connected_regions(
        (
            &ground_floor,
            0.0,
            edge((right, bottom), (right, bottom + WIDTH)),
        ),
        (
            &upper_floor,
            floor_height,
            edge((stair_top, bottom), (stair_top, bottom + WIDTH)),
        ),
    )
}

/// Ground floor (room_1, z = 0, x in [0, 10]), a flight climbing 3 m over 4 m away from it along y
/// in [0, 4], a landing at x in [14, 18], and the upper floor turning back over the ground floor's
/// far half, y in [4, 8]. Landing and upper floor are one L-shaped region (room_2, z = 3); the
/// flight joins them (connector).
pub fn switchback_stair() -> TwoConnectedRegions {
    // (10, 4) splits the ground floor's east wall so the flight has an edge of its own.
    let ground_floor = without_holes(ring(&[(0., 0.), (10., 0.), (10., 4.), (10., 8.), (0., 8.)]));
    let upper_floor = without_holes(ring(&[
        (0., 4.),
        (14., 4.),
        (14., 0.),
        (18., 0.),
        (18., 8.),
        (0., 8.),
    ]));
    two_connected_regions(
        (&ground_floor, 0.0, edge((10., 0.), (10., 4.))),
        (&upper_floor, 3.0, edge((14., 0.), (14., 4.))),
    )
}

/// Ground floor (room_1, x in [0, 10], z = 0), a flight (connector) climbing 3 m over 5 m across
/// the full width (x in [10, 15]), and a landing at the top (room_2, x in [15, 20], z = 3); y in
/// [0, 8] throughout.
/// Nothing lies over anything.
pub fn straight_stair_to_a_landing() -> TwoConnectedRegions {
    two_connected_regions(
        (
            &rectangle_region((0., 0.), (10., 8.)),
            0.0,
            edge((10., 0.), (10., 8.)),
        ),
        (
            &rectangle_region((15., 0.), (20., 8.)),
            3.0,
            edge((15., 0.), (15., 8.)),
        ),
    )
}

/// A stair that turns on a landing and climbs on: from a floor at z = 0 (room_1, x in [-1, 0], y in
/// [0, 2]) the first flight climbs 3 m out along y in [0, 2] to the landing (landing, x in [6, 8],
/// y in [0, 5], z = 3), and the second flight climbs 3 m on back along y in [3, 5] to a floor at
/// z = 6 (room_2, x in [-1, 0]). Between the flights the stairwell, open at the near end.
///
/// The flights lie beside each other in plan and overlap nowhere -- and still the far wall of the
/// stairwell stands 3 m up and climbs to 6, one metre in plan from someone at the foot of the first
/// flight.
pub fn stair_turning_on_a_landing() -> TwoConnectedRegionsWithLanding {
    // (6, 2) and (6, 3) split the landing's west side so each flight has an edge of its own.
    let landing = without_holes(ring(&[
        (6., 0.),
        (8., 0.),
        (8., 5.),
        (6., 5.),
        (6., 3.),
        (6., 2.),
    ]));
    let mut surface = GeometryBuilder::new();
    let room_1 = surface
        .add_region(&rectangle_region((-1., 0.), (0., 2.)), 0.0, "")
        .unwrap();
    let landing = surface.add_region(&landing, 3.0, "").unwrap();
    let room_2 = surface
        .add_region(&rectangle_region((-1., 3.), (0., 5.)), 6.0, "")
        .unwrap();
    let (from, to) = (edge((0., 0.), (0., 2.)), edge((6., 0.), (6., 2.)));
    surface
        .connect_regions(room_1, from, landing, to, "")
        .unwrap();
    let (from, to) = (edge((6., 3.), (6., 5.)), edge((0., 3.), (0., 5.)));
    surface
        .connect_regions(landing, from, room_2, to, "")
        .unwrap();
    TwoConnectedRegionsWithLanding {
        geometry: surface.build().unwrap(),
        room_1,
        room_2,
        landing,
    }
}

/// A corridor 45 m long and 2 m wide with door recesses down one side:
///
/// ```text
///          ┌┐    ┌┐    ┌┐    ┌┐    ┌┐    ┌┐    ┌┐
///     ┌────┘└────┘└────┘└────┘└────┘└────┘└────┘└───┐
///     │                                             │
///     └─────────────────────────────────────────────┘
/// ```
///
/// The long wall below has no corner along the way, so that triangulation creates slivers.
pub fn corridor_with_door_recesses() -> SingleRoom {
    from_polygon(corridor_ring(), Vec::new())
}

pub fn corridor_ring() -> Ring {
    const LENGTH: f64 = 45.0;
    const WIDTH: f64 = 2.0;
    const DEPTH: f64 = 0.3;
    // Walked back along the far wall, so the ring stays counter-clockwise.
    const DOORS: [Xy; 7] = [
        (42., 41.),
        (36., 35.),
        (30., 29.),
        (24., 23.),
        (18., 17.),
        (12., 11.),
        (6., 5.),
    ];
    let mut points = vec![(0., 0.), (LENGTH, 0.), (LENGTH, WIDTH)];
    for (near, far) in DOORS {
        points.extend([
            (near, WIDTH),
            (near, WIDTH + DEPTH),
            (far, WIDTH + DEPTH),
            (far, WIDTH),
        ]);
    }
    points.push((0., WIDTH));
    ring(&points)
}

/// Reproducible random numbers (SplitMix64).
pub struct Random(pub u64);

impl Random {
    /// Uniform in [`low`, `high`).
    pub fn uniform(&mut self, low: f64, high: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^= z >> 31;
        low + (high - low) * ((z >> 11) as f64 / (1_u64 << 53) as f64)
    }
}
