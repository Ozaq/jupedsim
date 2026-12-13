// SPDX-License-Identifier: LGPL-3.0-or-later
//! Models and agent states as `scripts/rust_port/random_models.hpp` writes them down.
#![allow(dead_code)]

use std::str::SplitWhitespace;

use simulator::{
    geometry::{Location, RegionId},
    kernel::Vector,
    operational_models::{
        AnticipationVelocityModel, AnticipationVelocityModelState, CollisionFreeSpeedModel,
        CollisionFreeSpeedModelState, CollisionFreeSpeedModelTordeux2016,
        CollisionFreeSpeedModelTordeux2016State, GeneralizedCentrifugalForceModel,
        GeneralizedCentrifugalForceModelState, MotivationCollisionFreeSpeedModel,
        MotivationCollisionFreeSpeedModelState, OperationalModel, OperationalModelState,
        SocialForceModel, SocialForceModelState, WarpDriverModel, WarpDriverModelState,
        WarpDriverParameters,
        agent_rng::{AgentRng, AgentRngSlot},
    },
};

pub struct Fields<'a>(pub SplitWhitespace<'a>);

impl<'a> Fields<'a> {
    pub fn next(&mut self) -> &'a str {
        self.0.next().expect("another field")
    }

    pub fn read<T: Field>(&mut self) -> T {
        T::read(self)
    }

    pub fn doubles<const N: usize>(&mut self) -> [f64; N] {
        std::array::from_fn(|_| self.read())
    }
}

/// What a line consists of.
pub trait Field {
    fn read(fields: &mut Fields<'_>) -> Self;
    /// Like C++ has it, with the same bits. All NaNs are the same.
    fn write(&self, line: &mut String);
}

impl Field for f64 {
    fn read(fields: &mut Fields<'_>) -> Self {
        f64::from_bits(u64::from_str_radix(fields.next(), 16).expect("bits"))
    }

    fn write(&self, line: &mut String) {
        let value = if self.is_nan() { f64::NAN } else { *self };
        line.push_str(&format!(" {:016x}", value.to_bits()));
    }
}

macro_rules! integer_field {
    ($($integer:ty),*) => {$(
        impl Field for $integer {
            fn read(fields: &mut Fields<'_>) -> Self {
                fields.next().parse().expect("an integer")
            }

            fn write(&self, line: &mut String) {
                line.push_str(&format!(" {self}"));
            }
        }
    )*};
}
integer_field!(i32, u64, usize);

impl Field for RegionId {
    fn read(fields: &mut Fields<'_>) -> Self {
        Self(fields.read())
    }

    fn write(&self, line: &mut String) {
        self.0.write(line);
    }
}

impl Field for Vector {
    fn read(fields: &mut Fields<'_>) -> Self {
        let [x, y] = fields.doubles();
        Self::new(x, y)
    }

    fn write(&self, line: &mut String) {
        self.x.write(line);
        self.y.write(line);
    }
}

impl Field for AgentRngSlot {
    fn read(fields: &mut Fields<'_>) -> Self {
        let field = fields.next();
        (field != "-").then(|| {
            let mut words = field.split(',').map(|word| word.parse().expect("a word"));
            AgentRng::from_state(std::array::from_fn(|_| words.next().expect("four words")))
        })
    }

    fn write(&self, line: &mut String) {
        // The state of a stream is private, but it is all there is to its `Debug` output.
        let text = self.map_or_else(|| "-".to_owned(), |rng| format!("{rng:?}"));
        line.push(' ');
        line.extend(
            text.chars()
                .filter(|c| c.is_ascii_digit() || matches!(c, ',' | '-')),
        );
    }
}

macro_rules! state_fields {
    ($($state:ident { $($field:ident),* })*) => {$(
        impl Field for $state {
            fn read(fields: &mut Fields<'_>) -> Self {
                $(let $field = fields.read();)*
                Self { $($field),* }
            }

            fn write(&self, line: &mut String) {
                $(self.$field.write(line);)*
            }
        }
    )*};
}
// In the order they are declared in C++.
state_fields! {
    SocialForceModelState {
        velocity, mass, desired_speed, reaction_time, agent_scale, obstacle_scale, force_distance,
        radius
    }
    GeneralizedCentrifugalForceModelState {
        orientation, speed, e0, orientation_delay, mass, tau, v0, av, a_min, b_min, b_max
    }
    CollisionFreeSpeedModelState {
        orientation, strength_neighbor_repulsion, range_neighbor_repulsion,
        strength_geometry_repulsion, range_geometry_repulsion, neighbor_repulsion_anisotropy,
        time_gap, v0, radius
    }
    CollisionFreeSpeedModelTordeux2016State { orientation, time_gap, v0, radius }
    MotivationCollisionFreeSpeedModelState {
        orientation, strength_neighbor_repulsion, range_neighbor_repulsion,
        strength_geometry_repulsion, range_geometry_repulsion, range_x_scale, range_y_scale,
        theta_max_upper_bound, agent_buffer, time_gap, v0, radius, heading_angle
    }
    AnticipationVelocityModelState {
        orientation, strength_neighbor_repulsion, range_neighbor_repulsion, wall_buffer_distance,
        anticipation_time, reaction_time, velocity, time_gap, v0, radius, rng
    }
    WarpDriverModelState {
        orientation, radius, v0, stuck_time, displacement_x, displacement_y, detour_time,
        detour_side, rng
    }
}

pub fn read_state(model: &str, fields: &mut Fields<'_>) -> OperationalModelState {
    match model {
        "SocialForce" => fields.read::<SocialForceModelState>().into(),
        "GeneralizedCentrifugalForce" => fields
            .read::<GeneralizedCentrifugalForceModelState>()
            .into(),
        "CollisionFreeSpeed" => fields.read::<CollisionFreeSpeedModelState>().into(),
        "CollisionFreeSpeedTordeux2016" => fields
            .read::<CollisionFreeSpeedModelTordeux2016State>()
            .into(),
        "MotivationCollisionFreeSpeed" => fields
            .read::<MotivationCollisionFreeSpeedModelState>()
            .into(),
        "AnticipationVelocity" => fields.read::<AnticipationVelocityModelState>().into(),
        "WarpDriver" => fields.read::<WarpDriverModelState>().into(),
        _ => panic!("unknown model {model}"),
    }
}

pub fn write_state(state: &OperationalModelState, line: &mut String) {
    match state {
        OperationalModelState::SocialForce(state) => state.write(line),
        OperationalModelState::GeneralizedCentrifugalForce(state) => state.write(line),
        OperationalModelState::CollisionFreeSpeed(state) => state.write(line),
        OperationalModelState::CollisionFreeSpeedTordeux2016(state) => state.write(line),
        OperationalModelState::MotivationCollisionFreeSpeed(state) => state.write(line),
        OperationalModelState::AnticipationVelocity(state) => state.write(line),
        OperationalModelState::WarpDriver(state) => state.write(line),
        OperationalModelState::Custom(_) => panic!("no custom model is compared"),
    }
}

pub fn read_model(fields: &mut Fields<'_>) -> (String, Box<dyn OperationalModel>) {
    let name = fields.next().to_owned();
    let model: Box<dyn OperationalModel> = match name.as_str() {
        "SocialForce" => {
            let [body_force, friction] = fields.doubles();
            Box::new(SocialForceModel::new(body_force, friction))
        }
        "GeneralizedCentrifugalForce" => {
            let [a, b, c, d, e, f, g, h] = fields.doubles();
            Box::new(GeneralizedCentrifugalForceModel::new(
                a, b, c, d, e, f, g, h,
            ))
        }
        "CollisionFreeSpeed" => Box::new(CollisionFreeSpeedModel::new()),
        "CollisionFreeSpeedTordeux2016" => {
            let [a, b, c, d] = fields.doubles();
            Box::new(CollisionFreeSpeedModelTordeux2016::new(a, b, c, d))
        }
        "MotivationCollisionFreeSpeed" => Box::new(MotivationCollisionFreeSpeedModel::new()),
        "AnticipationVelocity" => {
            Box::new(AnticipationVelocityModel::new(fields.read(), fields.read()))
        }
        "WarpDriver" => Box::new(
            WarpDriverModel::new(WarpDriverParameters {
                sigma: fields.read(),
                time_horizon: fields.read(),
                step_size: fields.read(),
                time_uncertainty: fields.read(),
                velocity_uncertainty_x: fields.read(),
                velocity_uncertainty_y: fields.read(),
                num_samples: fields.read(),
                rng_seed: fields.read(),
            })
            .expect("a valid sigma"),
        ),
        _ => panic!("unknown model {name}"),
    };
    (name, model)
}

pub fn write_location(location: &Location, line: &mut String) {
    location.xy().x.write(line);
    location.xy().y.write(line);
    location.region().write(line);
    location.z().write(line);
}
