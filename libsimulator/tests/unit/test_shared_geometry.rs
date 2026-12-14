// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not in the C++ suite: threads that use one geometry, the first time it is used. What CGAL builds
//! when it is first asked is built under a lock, and a geometry is shared on the strength of that
//! (`unsafe impl Sync for Surface`). The tests are as strict as any, but only a thread sanitizer
//! sees the race that is not there.

use std::{
    sync::{Arc, Barrier},
    thread,
};

use simulator::{
    floorfield_routing_engine::FloorfieldOptions,
    geometry::{Geometry, Location, NEAR_Z_TOLERANCE, RegionId},
    kernel::Point,
    operational_models::CollisionFreeSpeedModelTordeux2016State,
    simulation::Simulation,
    surface_mesh_shortest_path_routing_engine::SurfaceMeshShortestPathRoutingEngine,
};

use crate::{
    geometry_fixtures::{TwoConnectedRegionsWithLanding, Xy, u_stair},
    mesh_fixtures::{surface, two_levels_with_stair},
    simulation_fixtures::{at, model, route_to},
};

const THREADS: usize = 4;
const ROUNDS: usize = 6;

/// Runs `work` on `THREADS` threads that start together, and returns what each came to.
fn at_once<T: Send>(work: impl Fn() -> T + Sync) -> Vec<T> {
    let start = Barrier::new(THREADS);
    thread::scope(|scope| {
        let threads: Vec<_> = (0..THREADS)
            .map(|_| {
                scope.spawn(|| {
                    start.wait();
                    work()
                })
            })
            .collect();
        threads
            .into_iter()
            .map(|thread| thread.join().unwrap())
            .collect()
    })
}

/// Everything a model or a router asks the geometry, in the order in which they start to need it.
fn ask(
    geometry: &Arc<Geometry>,
    (from, from_region): (Xy, RegionId),
    (to, to_region): (Xy, RegionId),
) -> String {
    let below = geometry
        .get_location(Point::new(from.0, from.1), from_region)
        .unwrap();
    let above = geometry
        .get_location(Point::new(to.0, to.1), to_region)
        .unwrap();
    let near_z = geometry
        .get_location_near_z(above.xy(), above.z(), NEAR_Z_TOLERANCE)
        .unwrap();
    let walls = geometry.line_segments_in_range(&below, 12.).unwrap();
    let sees = geometry.no_geometry_between(&below, &above).unwrap();
    let clearance = geometry.clearance(&below).unwrap();
    let valid = geometry.is_valid_location(above.position_3d()).unwrap();
    let mut engine = SurfaceMeshShortestPathRoutingEngine::new(
        Arc::clone(geometry),
        SurfaceMeshShortestPathRoutingEngine::DEFAULT_WALL_CLEARANCE,
    )
    .unwrap();
    let path = engine
        .get_shortest_path(below.position_3d(), above.position_3d())
        .unwrap();
    let heading = engine.get_orientation(&below, &above).unwrap();
    // Every geometry has an id of its own.
    let place = |location: &Location| (location.xy(), location.region(), location.z().to_bits());
    let near_z = near_z.as_ref().map(place);
    format!(
        "{:?} {:?} {near_z:?} {walls:?} {sees} {clearance} {valid} {path:?} {heading:?}",
        place(&below),
        place(&above),
    )
}

fn ask_the_stairs(floors: &TwoConnectedRegionsWithLanding) -> String {
    let (down, up) = (((2., 2.), floors.room_1), ((16., 16.), floors.room_2));
    ask(&floors.geometry, down, up)
}

#[test]
fn threads_that_ask_a_new_geometry_at_once_get_the_same_answers() {
    let expected = ask_the_stairs(&u_stair());
    for _ in 0..ROUNDS {
        let floors = u_stair();
        for answer in at_once(|| ask_the_stairs(&floors)) {
            assert_eq!(answer, expected);
        }
    }
}

/// A flat `SIZE` x `SIZE` floor of two triangles per square: the more faces, the longer CGAL takes
/// to build its search tree, and the more likely it is that threads meet while it does.
fn big_floor() -> Arc<Geometry> {
    const SIZE: u32 = 30;
    let at = |x: u32, y: u32| y * (SIZE + 1) + x;
    let vertices: Vec<_> = (0..=SIZE)
        .flat_map(|y| (0..=SIZE).map(move |x| (f64::from(x), f64::from(y), 0.)))
        .collect();
    let squares = (0..SIZE).flat_map(|y| (0..SIZE).map(move |x| (x, y)));
    let faces: Vec<_> = squares
        .flat_map(|(x, y)| {
            let (a, b, c, d) = (at(x, y), at(x + 1, y), at(x + 1, y + 1), at(x, y + 1));
            [[a, b, c], [a, c, d]]
        })
        .collect();
    Geometry::new(surface(&vertices, &faces)).unwrap()
}

#[test]
fn threads_that_ask_a_big_new_geometry_at_once_get_the_same_answers() {
    let ask_the_floor = |geometry: &Arc<Geometry>| {
        ask(
            geometry,
            ((2.5, 3.25), RegionId(0)),
            ((27.5, 26.25), RegionId(0)),
        )
    };
    let expected = ask_the_floor(&big_floor());
    for _ in 0..ROUNDS {
        let floor = big_floor();
        for answer in at_once(|| ask_the_floor(&floor)) {
            assert_eq!(answer, expected);
        }
    }
}

#[test]
fn geometries_on_one_mesh_can_be_built_and_asked_in_threads() {
    let mesh = two_levels_with_stair();
    let answer = |geometry: &Geometry| {
        let regions: Vec<RegionId> = geometry.region_ids().collect();
        let faces = geometry.triangles().len();
        let hit = geometry.face_below(simulator::kernel::Point3 {
            x: 2.,
            y: 2.,
            z: 9.,
        });
        format!("{regions:?} {faces} {hit:?}")
    };
    let expected = answer(&Geometry::new(mesh.clone()).unwrap());
    for _ in 0..ROUNDS {
        let mesh = two_levels_with_stair();
        for got in at_once(|| answer(&Geometry::new(mesh.clone()).unwrap())) {
            assert_eq!(got, expected);
        }
    }
}

/// What a simulation of agents that have to take the stairs comes to.
fn climb(geometry: &Arc<Geometry>, floors: &TwoConnectedRegionsWithLanding) -> Vec<[u64; 3]> {
    let options = FloorfieldOptions::default();
    let sim = Simulation::new(Box::new(model()), Arc::clone(geometry), 0.02, options)
        .unwrap()
        .with_worker_count(2)
        .unwrap();
    let (route, _) = route_to(&sim, (16., 16.), floors.room_2).unwrap();
    for number in 0..12 {
        let here = at(&sim, (1. + f64::from(number) * 0.5, 2.), floors.room_1);
        let state = CollisionFreeSpeedModelTordeux2016State::default();
        sim.add_agent(&here, route, None, state.into(), String::new())
            .unwrap();
    }
    for _ in 0..40 {
        sim.iterate().unwrap();
    }
    let agents = sim.agents().unwrap();
    let position = |agent: &simulator::generic_agent::GenericAgent| {
        let (xy, z) = (agent.location.xy(), agent.location.z());
        [xy.x, xy.y, z].map(f64::to_bits)
    };
    agents.iter().map(position).collect()
}

#[test]
fn simulations_that_start_on_one_new_geometry_in_threads_do_the_same() {
    let expected = {
        let floors = u_stair();
        climb(&floors.geometry, &floors)
    };
    for _ in 0..2 {
        let floors = u_stair();
        for agents in at_once(|| climb(&floors.geometry, &floors)) {
            assert!(agents == expected);
        }
    }
}
