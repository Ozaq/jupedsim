// SPDX-License-Identifier: LGPL-3.0-or-later
//! Compares the operational models to the C++ version, bit for bit: what they say to new agents,
//! and where crowds walk.
//!
//! `data/model_vectors.txt` was written by `scripts/rust_port/model_vectors.sh`; its source
//! describes the format. Set `JPS_MODEL_VECTORS` to the path of another output to compare that
//! instead.

mod vectors;

use std::{env, fs, sync::Arc};

use simulator::{
    Result,
    agent_generations::AgentGenerations,
    agent_view::{AgentStep, AgentView},
    environment_query::EnvironmentQuery,
    generic_agent::GenericAgent,
    geometry::{Geometry, GeometryBuilder, Location, Walk},
    kernel::Point,
    neighborhood_search::NeighborhoodSearch,
    operational_models::OperationalModel,
    polygon::{PolyWithHoles, Ring},
};

use vectors::{Field, Fields, read_model, read_state, write_location, write_state};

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
#[cfg_attr(
    not(all(target_os = "macos", target_arch = "aarch64")),
    ignore = "the results depend on the math library and were recorded on an arm64 Mac; \
              set JPS_MODEL_VECTORS to a recording of this system"
)]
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
