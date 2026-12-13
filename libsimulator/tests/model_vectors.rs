// SPDX-License-Identifier: LGPL-3.0-or-later
//! Compares the operational models to the C++ version, bit for bit: what they say to new agents,
//! and where crowds walk.
//!
//! `data/model_vectors.txt` was written by `scripts/rust_port/model_vectors.sh`; its source
//! describes the format. Set `JPS_MODEL_VECTORS` to the path of another output to compare that
//! instead.

use std::{env, fs, str::SplitWhitespace, sync::Arc};

use simulator::{
    Result,
    agent_generations::AgentGenerations,
    agent_view::{AgentStep, AgentView},
    environment_query::EnvironmentQuery,
    generic_agent::GenericAgent,
    geometry::{Geometry, GeometryBuilder, Location, Walk},
    kernel::{Point, Vector},
    neighborhood_search::NeighborhoodSearch,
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
    polygon::{PolyWithHoles, Ring},
};

struct Fields<'a>(SplitWhitespace<'a>);

impl<'a> Fields<'a> {
    fn next(&mut self) -> &'a str {
        self.0.next().expect("another field")
    }

    fn read<T: Field>(&mut self) -> T {
        T::read(self)
    }

    fn doubles<const N: usize>(&mut self) -> [f64; N] {
        std::array::from_fn(|_| self.read())
    }
}

/// What a line consists of.
trait Field {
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

fn read_state(model: &str, fields: &mut Fields<'_>) -> OperationalModelState {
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

fn write_state(state: &OperationalModelState, line: &mut String) {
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

fn read_model(fields: &mut Fields<'_>) -> (String, Box<dyn OperationalModel>) {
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

fn read_geometry(fields: &mut Fields<'_>) -> Arc<Geometry> {
    let mut rings = (0..fields.read::<usize>())
        .map(|_| {
            (0..fields.read::<usize>())
                .map(|_| {
                    let [x, y] = fields.doubles();
                    Point::new(x, y)
                })
                .collect()
        })
        .collect::<Vec<Ring>>();
    let outer = rings.remove(0);
    let mut builder = GeometryBuilder::new();
    builder
        .add_region(
            &PolyWithHoles {
                outer,
                holes: rings,
            },
            0.0,
            "",
        )
        .unwrap();
    builder.build().unwrap()
}

fn read_location(geometry: &Geometry, fields: &mut Fields<'_>) -> Location {
    let [x, y] = fields.doubles();
    let location = geometry.get_location(Point::new(x, y), fields.read());
    let location = location.unwrap();
    assert_eq!(location.z(), fields.read::<f64>());
    location
}

fn write_location(location: &Location, line: &mut String) {
    location.xy().x.write(line);
    location.xy().y.write(line);
    location.region().write(line);
    location.z().write(line);
}

/// A model and its agents.
struct Part {
    geometry: Arc<Geometry>,
    model_name: String,
    model: Box<dyn OperationalModel>,
    agents: AgentGenerations,
    neighborhood_search: NeighborhoodSearch,
}

impl Part {
    fn new(
        geometry: Arc<Geometry>,
        (model_name, model): (String, Box<dyn OperationalModel>),
    ) -> Self {
        Self {
            geometry,
            model_name,
            model,
            agents: AgentGenerations::new(),
            neighborhood_search: NeighborhoodSearch::new(2.2),
        }
    }

    fn insert(&mut self, index: usize, agent: GenericAgent) {
        self.agents.current_mut().insert(index, agent);
        self.neighborhood_search.update(self.agents.current());
    }

    fn propose(&mut self, fields: &mut Fields<'_>) -> Vec<String> {
        let id = fields.next();
        let state = read_state(&self.model_name, fields);
        let location = read_location(&self.geometry, fields);
        let mut agent = GenericAgent::new(location, state);

        let agents = self.agents.current();
        let world = EnvironmentQuery::new(&self.geometry, &self.neighborhood_search, agents);
        let view = AgentView::new(world, &agent);
        if let Err(error) = self.model.check_model_constraint(&agent, &view) {
            let this = format!("agent {} ", agent.id);
            let message = error.to_string().replace(&this, &format!("agent {id} "));
            return vec![format!("E {message}")];
        }
        self.model.seed_agent_state(&mut agent.state).unwrap();
        self.insert(self.agents.current().len(), agent);
        vec!["K".to_owned()]
    }

    fn step(&mut self, fields: &mut Fields<'_>) -> Vec<String> {
        let dt = fields.read();
        for agent in self.agents.current_mut() {
            agent.route_orientation = fields.read();
        }
        let current_agents = self.agents.current().to_vec();
        let world =
            EnvironmentQuery::new(&self.geometry, &self.neighborhood_search, &current_agents);
        let mut lines = vec![];
        let result = self.agents.step(|current, next| -> Result<()> {
            let step = AgentStep::new(world, current, dt);
            let movement = self
                .model
                .compute_next_state(&current.state, &mut next.state, &step)?;
            let mut line = "N".to_owned();
            write_state(&next.state, &mut line);
            movement.write(&mut line);
            match world.walk_on_surface(&current.location, movement)? {
                Walk::Arrived(location) => {
                    next.location = location;
                    line.push_str(" L");
                    write_location(&location, &mut line);
                }
                Walk::Blocked(_) => line.push_str(" B"),
            }
            lines.push(line);
            Ok(())
        });
        if let Err(error) = result {
            lines.push(format!("E {error}"));
        }
        self.neighborhood_search.update(self.agents.current());
        lines
    }
}

/// A line with every NaN as Rust has it.
fn with_same_nans(line: &str) -> String {
    if !line.starts_with('N') {
        return line.to_owned();
    }
    let field = |field: &str| match u64::from_str_radix(field, 16) {
        Ok(bits) if field.len() == 16 && f64::from_bits(bits).is_nan() => {
            format!("{:016x}", f64::NAN.to_bits())
        }
        _ => field.to_owned(),
    };
    line.split(' ').map(field).collect::<Vec<_>>().join(" ")
}

#[test]
#[ignore = "needs the geometry"]
fn models_do_what_they_did_in_cpp() {
    let text = match env::var("JPS_MODEL_VECTORS") {
        Ok(path) => fs::read_to_string(path).unwrap(),
        Err(_) => include_str!("data/model_vectors.txt").to_owned(),
    };
    let mut geometry = None;
    let mut part: Option<Part> = None;
    let mut results = 0;
    let mut lines = text.lines().enumerate().peekable();
    while let Some((number, line)) = lines.next() {
        let mut fields = Fields(line.split_whitespace());
        let kind = fields.next();
        let actual = match (kind, &mut part) {
            ("D", _) => {
                geometry = Some(read_geometry(&mut fields));
                vec![]
            }
            ("M", _) => {
                let geometry = geometry.clone().expect("a geometry");
                part = Some(Part::new(geometry, read_model(&mut fields)));
                vec![]
            }
            ("F", Some(part)) => {
                let state = read_state(fields.next(), &mut fields);
                let location = read_location(&part.geometry, &mut fields);
                part.insert(0, GenericAgent::new(location, state));
                vec![]
            }
            ("U", Some(part)) => {
                let index: usize = fields.read();
                let state = read_state(&part.model_name, &mut fields);
                part.agents.current_mut()[index].state = state;
                vec![]
            }
            ("P", Some(part)) => part.propose(&mut fields),
            ("T", Some(part)) => part.step(&mut fields),
            _ => panic!("unexpected line {}", number + 1),
        };
        for actual in actual {
            let (number, expected) = lines.next().expect("a result");
            assert_eq!(
                actual,
                with_same_nans(expected),
                "line {} ({})",
                number + 1,
                part.as_ref().map_or("", |part| &part.model_name)
            );
            results += 1;
        }
        // The Rust version must not stop early either.
        if let Some((number, next)) = lines.peek() {
            let is_input = next.starts_with(['D', 'M', 'F', 'U', 'P', 'T']);
            assert!(is_input, "line {}: not reached: {next}", number + 1);
        }
    }
    assert!(results > 0);
    println!("{results} results compared");
}
