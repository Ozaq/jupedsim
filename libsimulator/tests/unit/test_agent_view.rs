// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    Result,
    agent_view::{AgentView, NeighborStateMapper, WallView},
    environment_query::EnvironmentQuery,
    generic_agent::GenericAgent,
    geometry::{Geometry, NEAR_Z_TOLERANCE},
    kernel::{Point, Vector, at_offset},
    line_segment::LineSegment,
    neighborhood_search::NeighborhoodSearch,
    operational_models::{
        CollisionFreeSpeedModelTordeux2016State, OperationalModelState, SocialForceModelState,
    },
};

use crate::geometry_fixtures::{self, SingleRoom};

fn make_agent(geo: &Geometry, (x, y, z): (f64, f64, f64)) -> GenericAgent {
    let location = geo.get_location_near_z(Point::new(x, y), z, NEAR_Z_TOLERANCE);
    GenericAgent::new(
        location.unwrap().unwrap(),
        CollisionFreeSpeedModelTordeux2016State::default(),
    )
}

fn open_geometry() -> SingleRoom {
    geometry_fixtures::rectangle((-100., -100.), (100., 100.))
}

/// Geometry with a thin wall at x≈1 that blocks line-of-sight across it.
fn walled_geometry() -> SingleRoom {
    geometry_fixtures::rectangle_with_hole((-100., -100.), (100., 100.), (0.9, -50.), (1.1, 50.))
}

/// Agents on a geometry, and the grid over them.
struct Environment<'a> {
    geometry: &'a Geometry,
    agents: Vec<GenericAgent>,
    neighborhood_search: NeighborhoodSearch,
}

impl<'a> Environment<'a> {
    fn new(geometry: &'a Geometry, positions: &[(f64, f64, f64)]) -> Self {
        let agents: Vec<_> = positions
            .iter()
            .map(|&position| make_agent(geometry, position))
            .collect();
        let mut neighborhood_search = NeighborhoodSearch::new(5.0);
        neighborhood_search.update(&agents);
        Self {
            geometry,
            agents,
            neighborhood_search,
        }
    }

    fn on_the_floor(geometry: &'a Geometry, positions: &[(f64, f64)]) -> Self {
        let positions: Vec<_> = positions.iter().map(|&(x, y)| (x, y, 0.0)).collect();
        Self::new(geometry, &positions)
    }

    fn query(&self) -> EnvironmentQuery<'_> {
        EnvironmentQuery::new(self.geometry, &self.neighborhood_search, &self.agents)
    }

    fn view(&self, agent: usize) -> AgentView<'_> {
        AgentView::new(self.query(), &self.agents[agent])
    }

    /// The first agent is the one most tests query from.
    fn first_agent_view(&self) -> AgentView<'_> {
        self.view(0)
    }
}

fn nearest(walls: impl IntoIterator<Item = WallView>) -> Option<WallView> {
    walls
        .into_iter()
        .min_by(|a, b| a.distance.total_cmp(&b.distance))
}

#[track_caller]
fn assert_near(a: f64, b: f64) {
    assert!((a - b).abs() <= 1e-12, "{a} is not near {b}");
}

#[test]
#[ignore = "needs the geometry"]
fn other_agents_in_range_excludes_self() {
    let room = open_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(0., 0.)]);
    let result = env.first_agent_view().other_agents_in_range(100.0).unwrap();
    assert!(result.is_empty());
}

#[test]
#[ignore = "needs the geometry"]
fn other_agents_in_range_no_filter_returns_all_in_radius() {
    let room = open_geometry();
    let positions = [(0., 0.), (1., 0.), (0., 1.), (-1., 0.)];
    let env = Environment::on_the_floor(&room.geometry, &positions);
    let result = env.first_agent_view().other_agents_in_range(5.0).unwrap();
    assert_eq!(result.len(), 3);
}

#[test]
#[ignore = "needs the geometry"]
fn other_agents_in_range_custom_filter_rejects_all() {
    let room = open_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(0., 0.), (1., 0.), (0., 1.)]);
    let result = env
        .first_agent_view()
        .other_agents_in_range_if(5.0, |_| Ok(false))
        .unwrap();
    assert!(result.is_empty());
}

#[test]
#[ignore = "needs the geometry"]
fn other_agents_in_range_custom_filter_selects_subset() {
    let room = open_geometry();
    // The last one is filtered out.
    let positions = [(0., 0.), (1., 0.), (0., 1.), (-1., 0.)];
    let env = Environment::on_the_floor(&room.geometry, &positions);
    let result = env
        .first_agent_view()
        .other_agents_in_range_if(5.0, |n| Ok(n.relative_position.x >= 0.0))
        .unwrap();

    assert_eq!(result.len(), 2);
    assert!(result.iter().all(|n| n.relative_position.x >= 0.0));
}

#[test]
#[ignore = "needs the geometry"]
fn no_geometry_between_filters_occluded_agents() {
    let room = walled_geometry();
    // The second is behind the wall, the third on the same side as the querying agent.
    let env = Environment::on_the_floor(&room.geometry, &[(0., 0.), (2., 0.), (0., 1.)]);
    let view = env.first_agent_view();
    let result = view
        .other_agents_in_range_if(5.0, |n| view.no_geometry_between(n))
        .unwrap();

    assert_eq!(result.len(), 1);
    assert_eq!(result[0].relative_position, Vector::new(0., 1.));
}

#[test]
#[ignore = "needs the geometry"]
fn other_agents_in_range_custom_filter_receives_no_self() {
    let room = open_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(0., 0.), (1., 0.)]);
    let mut calls = 0;
    env.first_agent_view()
        .other_agents_in_range_if(5.0, |_| {
            calls += 1;
            Ok(true)
        })
        .unwrap();
    assert_eq!(calls, 1);
}

#[test]
#[ignore = "needs the geometry"]
fn other_agents_in_range_out_of_radius_not_returned() {
    let room = open_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(0., 0.), (50., 0.)]);
    let result = env.first_agent_view().other_agents_in_range(1.0).unwrap();
    assert!(result.is_empty());
}

#[test]
#[ignore = "needs the geometry"]
fn agents_on_the_same_position_see_each_other() {
    let room = open_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(3., 4.), (3., 4.)]);
    let result = env.first_agent_view().other_agents_in_range(1.0).unwrap();

    assert_eq!(result.len(), 1);
    assert!(std::ptr::eq(
        &raw const *result[0].state,
        &env.agents[1].state
    ));
}

/// Every other test here queries from (0, 0) and would not notice a centre that silently defaults
/// to the origin.
#[test]
#[ignore = "needs the geometry"]
fn other_agents_in_range_centres_on_the_querying_agent_not_the_origin() {
    let room = open_geometry();
    // Its actual neighbor, and a decoy next to the origin.
    let env = Environment::on_the_floor(&room.geometry, &[(50., 30.), (51., 30.), (0.5, 0.)]);
    let result = env.first_agent_view().other_agents_in_range(2.0).unwrap();

    assert_eq!(result.len(), 1);
    assert_eq!(result[0].relative_position, Vector::new(1., 0.));
}

/// Not in the C++ suite.
#[test]
#[ignore = "needs the geometry"]
fn neighbors_are_seen_through_the_mapper() {
    struct ToSocialForce;
    impl NeighborStateMapper for ToSocialForce {
        fn map_to_current_state(&self, s: &OperationalModelState) -> Result<OperationalModelState> {
            let radius = s.collision_free_speed_tordeux2016()?.radius + 1.0;
            Ok(SocialForceModelState {
                radius,
                ..Default::default()
            }
            .into())
        }
    }

    let room = open_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(0., 0.), (1., 0.)]);
    let view = env.first_agent_view();
    assert!(!view.has_neighbor_mapping());
    let view = view.with_neighbor_state_mapping(&ToSocialForce);
    assert!(view.has_neighbor_mapping());
    let result = view.other_agents_in_range(5.0).unwrap();
    assert_eq!(result[0].state.social_force().unwrap().radius, 1.2);
}

#[test]
#[ignore = "needs the geometry"]
fn walls_in_range_are_relative_to_the_agent() {
    let room = walled_geometry();
    let position = Point::new(-1.0, 2.0);
    let env = Environment::on_the_floor(&room.geometry, &[(position.x, position.y)]);

    let segments = env
        .query()
        .line_segments_in_range(&env.agents[0].location, 3.0)
        .unwrap();
    let expected: Vec<_> = segments
        .iter()
        .map(|s| LineSegment::new(at_offset(s.p1 - position), at_offset(s.p2 - position)))
        .collect();
    assert!(!expected.is_empty());

    let walls: Vec<_> = env
        .first_agent_view()
        .walls_in_range(3.0)
        .unwrap()
        .collect();
    let actual: Vec<_> = walls.iter().map(|wall| wall.segment).collect();
    assert_eq!(actual, expected);

    // The near face of the wall block sits at x = 0.9, so measured from the agent it is 1.9 away.
    // Anything computed against the origin instead would report 0.9.
    assert_near(nearest(walls).unwrap().distance, 1.9);
}

#[test]
#[ignore = "needs the geometry"]
fn wall_view_projects_onto_the_wall_and_points_back_at_the_agent() {
    let room = walled_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(-1.0, 2.0)]);
    // The near face of the wall block spans the agent's y, so the agent faces it head on.
    let nearest = nearest(env.first_agent_view().walls_in_range(3.0).unwrap()).unwrap();

    assert_near(nearest.closest_point.x, 1.9);
    assert_near(nearest.closest_point.y, 0.0);
    assert_near(nearest.distance, 1.9);
    // The wall is to the agent's right, so a normal pointing back at the agent faces -x.
    assert_near(nearest.normal.x, -1.0);
    assert_near(nearest.normal.y, 0.0);
}

#[test]
#[ignore = "needs the geometry"]
fn walls_ahead_are_relative_to_the_agent() {
    let room = walled_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(-1.0, 2.0)]);

    // All three lines cross the same face of the wall block, which counts once.
    let walls = env
        .first_agent_view()
        .walls_ahead(Vector::new(3., 0.), 0.3)
        .unwrap();
    assert_eq!(walls.len(), 1);
    // The near face sits at x = 0.9, 1.9 ahead of the agent.
    assert_near(walls[0].segment.p1.x, 1.9);
    assert_near(walls[0].segment.p2.x, 1.9);
    assert_near(walls[0].distance, 1.9);
    assert_near(walls[0].normal.x, -1.0);
    assert_near(walls[0].normal.y, 0.0);
}

#[test]
#[ignore = "needs the geometry"]
fn walls_ahead_beyond_the_look_ahead_are_not_seen() {
    let room = walled_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(-1.0, 2.0)]);
    let walls = env
        .first_agent_view()
        .walls_ahead(Vector::new(1.5, 0.), 0.3)
        .unwrap();
    assert!(walls.is_empty());
}

#[test]
#[ignore = "needs the geometry"]
fn walls_ahead_see_the_wall_beside_the_agent() {
    // Walking along the wall block's near face (x = 0.9), 0.2 to the side of it.
    let room = walled_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(0.7, 0.0)]);
    let ahead = Vector::new(0., 3.);
    let location = env.agents[0].location;

    assert_eq!(location.wall_along(&room.geometry, ahead).unwrap(), None);
    let walls = env.first_agent_view().walls_ahead(ahead, 0.3).unwrap();
    assert_eq!(walls.len(), 1);
    assert_near(walls[0].distance, 0.2);
    assert_near(walls[0].normal.x, -1.0);
}

#[test]
#[ignore = "needs the geometry"]
fn walls_ahead_see_a_corner_the_centre_line_misses() {
    // Walking down past the block's top corner (0.9, 50), 0.15 beside it: the centre line stays in
    // the walkable area, the right-hand line crosses the block's top edge.
    let room = walled_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(0.75, 50.6)]);
    let ahead = Vector::new(0., -3.);
    let location = env.agents[0].location;

    assert_eq!(location.wall_along(&room.geometry, ahead).unwrap(), None);
    let walls = env.first_agent_view().walls_ahead(ahead, 0.3).unwrap();
    assert_eq!(walls.len(), 1);
    assert_near(walls[0].closest_point.x, 0.15);
    assert_near(walls[0].closest_point.y, -0.6);
}

#[test]
#[ignore = "needs the geometry"]
fn walls_ahead_keep_distinct_walls_in_a_corner() {
    // Walking along the top wall (y = 100) towards the right wall (x = 100): the centre and the
    // right-hand line leave through x = 100, the left-hand line would start behind y = 100.
    let room = open_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(99.0, 99.8)]);

    let mut walls = env
        .first_agent_view()
        .walls_ahead(Vector::new(3., 0.), 0.3)
        .unwrap();
    walls.sort_by(|a, b| a.distance.total_cmp(&b.distance));
    assert_eq!(walls.len(), 2);
    assert_near(walls[0].distance, 0.2);
    assert_near(walls[0].normal.y, -1.0);
    assert_near(walls[1].distance, 1.0);
    assert_near(walls[1].normal.x, -1.0);
}

#[test]
#[ignore = "needs the geometry"]
fn walls_ahead_report_a_corner_as_a_point_wall() {
    // The centre line leaves exactly through the corner (100, 100), 5 away; the side lines leave
    // through the two walls that meet there.
    let room = open_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(96.0, 97.0)]);

    let walls = env
        .first_agent_view()
        .walls_ahead(Vector::new(8., 6.), 0.3)
        .unwrap();
    assert_eq!(walls.len(), 3);
    let corner = walls.iter().find(|w| w.segment.p1 == w.segment.p2).unwrap();
    assert_near(corner.distance, 5.0);
    assert_near(corner.normal.x, -0.8);
    assert_near(corner.normal.y, -0.6);
}

#[test]
#[ignore = "needs the geometry"]
fn walls_ahead_without_a_direction_see_no_wall() {
    // 0.2 beside the block's near face, but with nowhere to look.
    let room = walled_geometry();
    let env = Environment::on_the_floor(&room.geometry, &[(0.7, 0.0)]);
    let walls = env.first_agent_view().walls_ahead(Vector::ZERO, 0.3);
    assert!(walls.unwrap().is_empty());
}

#[test]
#[ignore = "needs the geometry"]
fn agents_on_another_storey_are_not_neighbours() {
    // Two floors sharing a footprint, one agent on each, standing at the same (x, y) three metres
    // apart in height. The neighbourhood grid searches by (x, y) and offers them to each other; one
    // is standing well above the other's head and cannot touch them.
    let floors = geometry_fixtures::stacked_floors((0., 0.), (10., 10.), 3.0);
    let env = Environment::new(&floors.geometry, &[(5., 5., 0.), (5., 5., 3.)]);

    assert!(env.view(0).other_agents_in_range(10.0).unwrap().is_empty());
    assert!(env.view(1).other_agents_in_range(10.0).unwrap().is_empty());
}

#[test]
#[ignore = "needs the geometry"]
fn agents_on_the_same_storey_still_are() {
    // The same geometry, both agents on the lower floor: the filter must not swallow those.
    let floors = geometry_fixtures::stacked_floors((0., 0.), (10., 10.), 3.0);
    let env = Environment::on_the_floor(&floors.geometry, &[(5., 5.), (6., 5.)]);
    assert_eq!(env.view(0).other_agents_in_range(10.0).unwrap().len(), 1);
}

#[test]
#[ignore = "needs the geometry"]
fn a_neighbour_close_enough_to_touch_can_still_be_on_another_storey() {
    // A mezzanine 1.5 m up, so the height band keeps both as candidates and what has to tell them
    // apart is which sheet each stands on. Nothing is between them in plan either: no wall on
    // either floor, and no seam between them.
    let floors = geometry_fixtures::stacked_floors((0., 0.), (10., 10.), 1.5);
    let positions = [(2., 5., 0.), (4., 5., 0.), (6., 5., 1.5)];
    let env = Environment::new(&floors.geometry, &positions);

    let view = env.view(0);
    let seen = view
        .other_agents_in_range_if(10.0, |n| view.no_geometry_between(n))
        .unwrap();

    assert_eq!(seen.len(), 1);
    assert_eq!(seen[0].relative_position, Vector::new(2., 0.));
}
