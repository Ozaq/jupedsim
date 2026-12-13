// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not in the C++ suite.
use simulator::operational_models::{
    AgentState, ModelState, OperationalModelState, SocialForceModelState, WarpDriverModelState,
    validate_constraint,
};

#[test]
fn validate_constraint_checks_the_bounds() {
    let check = |value, exclude_min| validate_constraint(value, 0.0, 2.0, "radius", exclude_min);
    assert!(check(0.0, false).is_ok());
    assert!(check(2.0, false).is_ok());
    assert!(check(2.0, true).is_ok());
    assert!(check(f64::NAN, false).is_err());
    assert_eq!(
        check(2.5, false).unwrap_err().to_string(),
        "Model constraint violation: radius 2.5 not in allowed range, radius needs to be in [0,2]"
    );
    assert_eq!(
        check(0.0, true).unwrap_err().to_string(),
        "Model constraint violation: radius 0 not in allowed range, radius needs to be in (0,2]"
    );
}

#[test]
fn a_state_is_not_one_of_another_model() {
    let mut state = OperationalModelState::from(SocialForceModelState::default());
    SocialForceModelState::of_mut(&mut state).unwrap().radius = 0.7;
    assert_eq!(SocialForceModelState::of(&state).unwrap().radius, 0.7);
    let error = WarpDriverModelState::of(&state).unwrap_err();
    assert_eq!(error.to_string(), "bad_variant_access");
}
