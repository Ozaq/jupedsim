// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    generic_agent::GenericAgent,
    kernel::Point,
    operational_models::{
        AnticipationVelocityModelState, CollisionFreeSpeedModelState,
        CollisionFreeSpeedModelTordeux2016State, GeneralizedCentrifugalForceModelState,
        MotivationCollisionFreeSpeedModelState, OperationalModelState, SocialForceModelState,
        WarpDriverModelState,
    },
};

use crate::geometry_fixtures;

fn make_agent(state: impl Into<OperationalModelState>) -> GenericAgent {
    let room = geometry_fixtures::rectangle((-10., -10.), (10., 10.));
    let location = room
        .geometry
        .get_location(Point::ORIGIN, room.room_id)
        .unwrap();
    GenericAgent::new(location, state)
}

#[test]
fn formats_the_name() {
    let mut agent = make_agent(CollisionFreeSpeedModelState::default());
    agent.name = "anna".to_owned();
    assert!(agent.to_string().contains("name='anna'"));
}

// The C++ tests of the other models only check that nothing is thrown. The texts here are what the
// C++ prints.

#[test]
fn formats_generalized_centrifugal_force_model_agent() {
    let agent = make_agent(GeneralizedCentrifugalForceModelState::default());
    assert_eq!(
        agent.to_string(),
        format!(
            "Agent[id={}, name='', route=0, stage=0, route_orientation=(0, 0), target=(0, 0, 0, \
             region=0), pos=(0, 0, 0, region=0), state=GCFM[orientation=(1, 0), speed=0]]",
            agent.id
        )
    );
}

#[test]
fn formats_collision_free_speed_model_tordeux2016_agent() {
    assert_eq!(
        CollisionFreeSpeedModelTordeux2016State::default().to_string(),
        "CollisionFreeSpeedModelTordeux2016[orientation=(0, 0), timeGap=1, v0=1.2, radius=0.2]"
    );
}

#[test]
fn formats_collision_free_speed_model_agent() {
    assert_eq!(
        CollisionFreeSpeedModelState::default().to_string(),
        "CollisionFreeSpeedModel[orientation=(0, 0), strengthNeighborRepulsion=3.34, \
         rangeNeighborRepulsion=0.129, strengthGeometryRepulsion=5.77, \
         rangeGeometryRepulsion=0.052, neighborRepulsionAnisotropy=0.5, timeGap=1.01, v0=1.2, \
         radius=0.119]"
    );
}

#[test]
fn formats_anticipation_velocity_model_agent() {
    assert_eq!(
        AnticipationVelocityModelState::default().to_string(),
        "AnticipationVelocityModel[orientation=(0, 0), strengthNeighborRepulsion=8, \
         rangeNeighborRepulsion=0.1, wallBufferDistance=0.1, timeGap=1.06, v0=1.2, radius=0.2, \
         reactionTime=0.3, anticipationTime=1, velocity=(0, 0)]"
    );
}

#[test]
fn formats_social_force_model_agent() {
    assert_eq!(
        SocialForceModelState::default().to_string(),
        "SFM[velocity=(0, 0), m=80, v0=0.8, tau=0.5, A_ped=2000, A_obst=2000, B=0.08, r=0.3]"
    );
}

/// Not in the C++ suite.
#[test]
fn formats_motivation_collision_free_speed_model_agent() {
    assert_eq!(
        MotivationCollisionFreeSpeedModelState::default().to_string(),
        "MotivationCollisionFreeSpeedModel[orientation=(1, 0), strengthNeighborRepulsion=8, \
         rangeNeighborRepulsion=0.1, strengthGeometryRepulsion=5, rangeGeometryRepulsion=0.02, \
         rangeXScale=20, rangeYScale=8, thetaMaxUpperBound=1.57, agentBuffer=0, timeGap=1, \
         v0=1.2, radius=0.2, headingAngle=0]"
    );
}

/// Not in the C++ suite.
#[test]
fn formats_warp_driver_model_agent() {
    assert_eq!(
        WarpDriverModelState::default().to_string(),
        "WarpDriver[orientation=(0, 0), radius=0.15, v0=1.2]"
    );
}
