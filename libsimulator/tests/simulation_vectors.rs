// SPDX-License-Identifier: LGPL-3.0-or-later
//! Compares whole simulations to the C++ version, bit for bit: where agents walk, what they reach,
//! which ids everything gets, every answer and every error.
//!
//! `data/simulation_vectors.txt` was written by `scripts/rust_port/simulation_vectors.sh`; its source
//! describes the format. Set `JPS_SIMULATION_VECTORS` to the path of another output to compare that
//! instead.

mod vectors;

use std::{cell::Cell, env, fs, sync::Arc};

use simulator::{
    Error, Result,
    agent_view::{AgentStep, AgentView, NeighborStateMapper},
    floorfield_routing_engine::{FloorfieldOptions, GridInfo, SpeedGrid},
    generic_agent::{AgentId, GenericAgent},
    geometry::{Geometry, GeometryBuilder, Location, RegionId},
    kernel::{Point, Vector},
    line_segment::LineSegment,
    operational_models::{OperationalModel, OperationalModelState, OperationalModelType},
    polygon::{PolyWithHoles, Polygon, Ring},
    route::{RouteId, RouteTransitionDescription, TransitionDescription},
    simulation::Simulation,
    stage::{StageId, StageKind},
    stage_description::{StageArea, StageDescription},
};
use vectors::{Field, Fields, read_model, read_state, write_location, write_state};

// How many more calls of each callback succeed and which one fails then, 0 for none. The model is
// owned by the simulation, so they are kept outside of it.
thread_local! {
    static CHECK: Cell<u32> = const { Cell::new(0) };
    static SEED: Cell<u32> = const { Cell::new(0) };
    static COMPUTE: Cell<u32> = const { Cell::new(0) };
}

fn count(calls_left: &'static std::thread::LocalKey<Cell<u32>>, callback: &str) -> Result<()> {
    match calls_left.get() {
        0 => return Ok(()),
        calls => calls_left.set(calls - 1),
    }
    if calls_left.get() == 0 {
        return Err(Error::Simulation(format!(
            "The {callback} callback failed."
        )));
    }
    Ok(())
}

/// The model of a simulation, whose callbacks fail when told to.
struct FailingModel {
    model: Box<dyn OperationalModel>,
    mapped: bool,
}

struct IdentityMapper;

impl NeighborStateMapper for IdentityMapper {
    fn map_to_current_state(&self, state: &OperationalModelState) -> Result<OperationalModelState> {
        Ok(state.clone())
    }
}

impl OperationalModel for FailingModel {
    fn model_type(&self) -> OperationalModelType {
        self.model.model_type()
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        count(&COMPUTE, "compute")?;
        if self.mapped {
            let step = step.with_neighbor_state_mapping(&IdentityMapper);
            return self.model.compute_next_state(current, next, &step);
        }
        self.model.compute_next_state(current, next, step)
    }

    /// The calls are counted by the thread, in the order of the agents.
    fn supports_parallel_step(&self) -> bool {
        false
    }

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()> {
        count(&CHECK, "check")?;
        self.model.check_model_constraint(agent, view)
    }

    fn seed_agent_state(&mut self, state: &mut OperationalModelState) -> Result<()> {
        count(&SEED, "seed")?;
        self.model.seed_agent_state(state)
    }
}

/// The text of a result that may have failed.
fn text_of(result: Result<String>) -> String {
    result.unwrap_or_else(|error| {
        let kind = match &error {
            Error::Simulation(_) => "Simulation",
            Error::NotFound(_) => "NotFound",
            Error::InvalidValue(_) => "InvalidValue",
            Error::InvalidType(_) => "InvalidType",
            Error::Internal(_) => "Internal",
            Error::OutOfMemory(_) => "OutOfMemory",
            Error::WrongStateType => "WrongStateType",
            Error::External(_) => "External",
        };
        format!("E {kind} {error}")
    })
}

fn push(text: &mut String, field: impl std::fmt::Display) {
    text.push(' ');
    text.push_str(&field.to_string());
}

fn ok(result: Result<()>) -> Result<String> {
    result.map(|()| "ok".to_owned())
}

fn bits(value: f64) -> String {
    let mut text = String::new();
    value.write(&mut text);
    text.split_off(1)
}

fn ids(ids: impl IntoIterator<Item = impl std::fmt::Display>) -> String {
    let mut text = "ids".to_owned();
    for id in ids {
        push(&mut text, id);
    }
    text
}

fn or_dash<T: std::fmt::Display>(id: Option<T>) -> String {
    id.map_or_else(|| "-".to_owned(), |id| id.to_string())
}

fn name_or_dash(name: &str) -> &str {
    if name.is_empty() { "-" } else { name }
}

fn read_name(fields: &mut Fields<'_>) -> String {
    let name = fields.next();
    if name == "-" { "" } else { name }.to_owned()
}

fn read_optional(fields: &mut Fields<'_>) -> Option<u64> {
    let id = fields.next();
    (id != "-").then(|| id.parse().expect("an id"))
}

fn read_point(fields: &mut Fields<'_>) -> Point {
    let [x, y] = fields.doubles();
    Point::new(x, y)
}

fn read_ring(fields: &mut Fields<'_>) -> Ring {
    let count: usize = fields.read();
    (0..count).map(|_| read_point(fields)).collect()
}

fn read_seam(fields: &mut Fields<'_>) -> (RegionId, LineSegment) {
    let region = fields.read();
    (
        region,
        LineSegment::new(read_point(fields), read_point(fields)),
    )
}

fn read_region(fields: &mut Fields<'_>) -> (f64, PolyWithHoles) {
    let height = fields.read();
    let rings: usize = fields.read();
    let outer = read_ring(fields);
    let holes = (1..rings).map(|_| read_ring(fields)).collect();
    (height, PolyWithHoles { outer, holes })
}

/// A place that is looked up when it is used, as this may fail.
#[derive(Clone, Copy)]
struct Spot(Point, RegionId);

impl Spot {
    fn read(fields: &mut Fields<'_>) -> Self {
        Self(read_point(fields), fields.read())
    }

    fn of(self, sim: &Simulation) -> Result<Location> {
        sim.get_location(self.0, self.1)
    }
}

/// The values to set for a region with the speeds `values`, see the C++.
fn speed_values(mut values: Vec<f64>, kind: u32, mut seed: u64) -> Vec<f64> {
    let mut draw = || {
        seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = seed;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 * 2_f64.powi(-53)
    };
    let walkable = values.iter().position(|speed| *speed > 0.0);
    let Some(walkable) = walkable else {
        return values;
    };
    match kind {
        0 => {
            for value in &mut values {
                *value *= 0.25 + 4.0 * draw();
            }
        }
        1 => {
            let factor = 0.05 + draw();
            for (i, value) in values.iter_mut().enumerate() {
                *value *= if i % 7 < 3 { factor } else { 2.0 };
            }
        }
        2 => {
            for value in &mut values {
                *value = if *value > 0.0 { 1.5 } else { -draw() };
            }
        }
        3 => {
            values.pop();
        }
        4 => values.clear(),
        5 => values[walkable] = 0.0,
        6 => values[walkable] = f64::NAN,
        7 => values[walkable] = f64::INFINITY,
        _ => values[walkable] = 0.0099,
    }
    values
}

fn text_of_grid(info: &GridInfo) -> String {
    let GridInfo {
        origin,
        width,
        height,
        cell_size,
    } = *info;
    let [x, y, cell_size] = [origin.x, origin.y, cell_size].map(bits);
    format!("{x} {y} {width} {height} {cell_size}")
}

fn text_of_speeds(grid: &SpeedGrid) -> String {
    let mut text = text_of_grid(&grid.info);
    for value in &grid.values {
        value.write(&mut text);
    }
    text
}

fn read_route(fields: &mut Fields<'_>) -> impl Fn() -> Result<Vec<RouteTransitionDescription>> {
    enum Next {
        Fixed(StageId),
        RoundRobin(Vec<(StageId, u64)>),
        LeastTargeted(Vec<StageId>),
    }
    let count: usize = fields.read();
    let transitions: Vec<_> = (0..count)
        .map(|_| {
            let source = read_optional(fields).map(StageId::from);
            let next = match fields.next() {
                "F" => Next::Fixed(fields.read::<u64>().into()),
                "R" => {
                    let count: usize = fields.read();
                    let stages = (0..count).map(|_| (fields.read::<u64>().into(), fields.read()));
                    Next::RoundRobin(stages.collect())
                }
                _ => {
                    let count: usize = fields.read();
                    let stages = (0..count).map(|_| fields.read::<u64>().into());
                    Next::LeastTargeted(stages.collect())
                }
            };
            (source, next)
        })
        .collect();
    move || {
        transitions
            .iter()
            .map(|(source, next)| {
                let transition = match next {
                    Next::Fixed(next) => TransitionDescription::fixed(*next),
                    Next::RoundRobin(stages) => TransitionDescription::round_robin(stages.clone()),
                    Next::LeastTargeted(stages) => {
                        TransitionDescription::least_targeted(stages.clone())
                    }
                };
                Ok(RouteTransitionDescription {
                    source: *source,
                    transition: transition?,
                })
            })
            .collect()
    }
}

#[derive(Default)]
struct Scenario {
    builder: GeometryBuilder,
    geometry: Option<Arc<Geometry>>,
    model: Option<Box<dyn OperationalModel>>,
    sim: Option<Simulation>,
}

impl Scenario {
    fn new_simulation(&mut self, fields: &mut Fields<'_>) -> Result<String> {
        for calls_left in [&CHECK, &SEED, &COMPUTE] {
            calls_left.set(0);
        }
        let dt = fields.read();
        let options = FloorfieldOptions {
            cell_size: fields.read(),
            wall_influence_radius: fields.read(),
        };
        let model = FailingModel {
            model: self.model.take().expect("a model"),
            mapped: fields.next() == "1",
        };
        let geometry = self.geometry.insert(self.builder.build().unwrap());
        self.sim = Some(Simulation::new(
            Box::new(model),
            Arc::clone(geometry),
            dt,
            options,
        )?);
        Ok("ok".to_owned())
    }

    fn perform(&mut self, operation: &str, fields: &mut Fields<'_>) -> Result<String> {
        match operation {
            "region" => {
                let (height, polygon) = read_region(fields);
                let id = self.builder.add_region(&polygon, height, "")?;
                return Ok(id.to_string());
            }
            "connect" => {
                let ((from, from_edge), (to, to_edge)) = (read_seam(fields), read_seam(fields));
                let id = self
                    .builder
                    .connect_regions(from, from_edge, to, to_edge, "")?;
                return Ok(id.to_string());
            }
            "simulation" => return self.new_simulation(fields),
            _ => {}
        }
        let sim = self.sim.as_ref().expect("a simulation");
        match operation {
            "stage" => add_stage(sim, fields),
            "route" => {
                let name = read_name(fields);
                let transitions = read_route(fields);
                Ok(sim.add_route(&transitions()?, name)?.to_string())
            }
            "agent" => {
                let spot = Spot::read(fields);
                let route = RouteId::from(fields.read::<u64>());
                let first = read_optional(fields).map(StageId::from);
                let name = read_name(fields);
                let state = read_state(fields.next(), fields);
                let id = sim.add_agent(&spot.of(sim)?, route, first, state, name)?;
                Ok(id.to_string())
            }
            "steer" => {
                let (spot, steer_to) = (Spot::read(fields), Spot::read(fields));
                let name = read_name(fields);
                let state = read_state(fields.next(), fields);
                let (from, to) = (spot.of(sim)?, steer_to.of(sim)?);
                Ok(sim.add_steered_agent(&from, &to, state, name)?.to_string())
            }
            "reroute" => {
                let agent = AgentId::from(fields.read::<u64>());
                let route = RouteId::from(fields.read::<u64>());
                let first = read_optional(fields).map(StageId::from);
                ok(sim.reroute(agent, route, first))
            }
            "reroute_to_stage" => {
                let agent = AgentId::from(fields.read::<u64>());
                ok(sim.reroute_to_stage(agent, fields.read::<u64>().into()))
            }
            "reroute_to_location" => {
                let agent = AgentId::from(fields.read::<u64>());
                ok(sim.reroute_to_location(agent, &Spot::read(fields).of(sim)?))
            }
            "mark" => ok(sim.mark_agent_for_removal(fields.read::<u64>().into())),
            "state" => {
                let agent = AgentId::from(fields.read::<u64>());
                let state = read_state(fields.next(), fields);
                sim.agent_mut(agent)?.state = state;
                Ok("ok".to_owned())
            }
            "fail" => {
                let calls_left = match fields.next() {
                    "check" => &CHECK,
                    "seed" => &SEED,
                    _ => &COMPUTE,
                };
                calls_left.set(fields.next().parse().expect("a count"));
                Ok("ok".to_owned())
            }
            "dump" => everything(sim),
            "describe" => {
                let kind = fields.next();
                let id: u64 = fields.read();
                Ok(match kind {
                    "agent" => sim.agent(id.into())?.to_string(),
                    "stage" => sim.stage(id.into())?.to_string(),
                    _ => sim.route(id.into())?.to_string(),
                })
            }
            "close" => ok(sim.close()),
            _ => ask(sim, operation, fields),
        }
    }
}

fn add_stage(sim: &Simulation, fields: &mut Fields<'_>) -> Result<String> {
    let kind = match fields.next() {
        "X" => StageKind::Exit,
        _ => StageKind::Waypoint,
    };
    let name = read_name(fields);
    let count: usize = fields.read();
    let areas = (0..count)
        .map(|_| (fields.read(), read_ring(fields)))
        .collect::<Vec<_>>()
        .into_iter()
        .map(|(region_id, ring)| {
            let polygon = Polygon::new(&ring)?;
            Ok(StageArea { polygon, region_id })
        })
        .collect::<Result<_>>()?;
    let id = sim.add_stage(&StageDescription { kind, areas }, name)?;
    Ok(id.to_string())
}

/// What does not change who is where.
fn ask(sim: &Simulation, operation: &str, fields: &mut Fields<'_>) -> Result<String> {
    match operation {
        "range" => {
            let spot = Spot::read(fields);
            Ok(ids(sim.agents_in_range(&spot.of(sim)?, fields.read())?))
        }
        "polygon" => {
            let region = fields.read();
            let polygon = Polygon::new(&read_ring(fields))?;
            Ok(ids(sim.agents_in_polygon(&polygon, region)?))
        }
        "named" => Ok(or_dash(sim.agent_named(fields.next())?)),
        "location" => {
            let mut text = String::new();
            write_location(&Spot::read(fields).of(sim)?, &mut text);
            Ok(text.split_off(1))
        }
        "travel_times" => {
            let mut text = String::new();
            for (region, grid) in sim.travel_times(fields.read::<u64>().into())? {
                text += &format!("{region} {} ", text_of_grid(&grid.info));
                for value in grid.values {
                    text += &format!("{} ", bits(value));
                }
                for value in grid.directions {
                    text += &format!("{} {} ", bits(value.x), bits(value.y));
                }
            }
            Ok(text)
        }
        "travel_time" => {
            let stage = StageId::from(fields.read::<u64>());
            let from = Spot::read(fields).of(sim)?;
            Ok(bits(sim.travel_time(stage, &from)?))
        }
        "speeds" => {
            let mut text = String::new();
            for (region, grid) in sim.default_speed_fields()? {
                text += &format!("{region} {} ", text_of_speeds(&grid));
            }
            Ok(text)
        }
        "custom_speeds" => {
            let stage = StageId::from(fields.read::<u64>());
            let mut text = String::new();
            for (region, grid) in sim.custom_speed_fields(stage)? {
                let has_one = u8::from(sim.has_custom_speed_field(stage, region)?);
                let grid = or_dash(grid.as_ref().map(text_of_speeds));
                text += &format!("{region} {has_one} {grid} ");
            }
            Ok(text)
        }
        "grid" => Ok(text_of_grid(&sim.grid_info(fields.read())?)),
        "set_speeds" => {
            let stage = read_optional(fields).map(StageId::from);
            let region = fields.read();
            let kind = fields.next().parse().expect("a kind");
            let seed = fields.read();
            let values = sim
                .default_speed_fields()?
                .remove(&region)
                .map_or_else(Vec::new, |grid| speed_values(grid.values, kind, seed));
            ok(match stage {
                Some(stage) => sim.set_custom_speed_field(stage, region, &values),
                None => sim.set_default_speed_field(region, &values),
            })
        }
        "clear_speeds" => {
            let stage = StageId::from(fields.read::<u64>());
            ok(sim.clear_custom_speed_field(stage, fields.read()))
        }
        _ => panic!("unknown operation {operation}"),
    }
}

fn everything(sim: &Simulation) -> Result<String> {
    let mut text = format!(
        "{} {} {}",
        sim.iteration()?,
        bits(sim.elapsed_time()?),
        sim.agent_count()?
    );
    for agent in &*sim.agents()? {
        text += &format!(
            " A {} {} {} {} {} {}",
            agent.id,
            name_or_dash(&agent.name),
            agent.route_id().map_or(0, RouteId::get),
            agent.stage_id().map_or(0, StageId::get),
            u8::from(agent.target_reached),
            u8::from(agent.leaving),
        );
        write_location(&agent.location, &mut text);
        agent.route_orientation.write(&mut text);
        push(&mut text, agent.current_target);
        text.push(' ');
        write_state(&agent.state, &mut text);
    }
    for record in sim.reached_targets()? {
        text += &format!(" R {} {}", record.agent_id, record.target);
        record.time.write(&mut text);
        write_location(&record.location, &mut text);
    }
    for record in sim.removed_agents()? {
        text += &format!(" X {} {}", record.agent_id, or_dash(record.exit));
        record.time.write(&mut text);
    }
    for id in sim.stage_ids()? {
        text += &format!(" S {id} {}", sim.stage(id)?.count_targeting());
    }
    push(&mut text, ids(sim.route_ids()?));
    Ok(text)
}

fn hash(text: &str) -> String {
    let hash = text.bytes().fold(0xcbf2_9ce4_8422_2325, |hash, byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
    });
    format!("{hash:016x}")
}

/// Panics unless `actual` is what the C++ did, as line `number` says.
fn compare(actual: &str, (number, expected): (usize, &str), operation: &str, scenario: &str) {
    let (is_hash, expected) = match expected.split_at(2) {
        ("# ", hash) => (true, hash),
        ("= ", text) => (false, text),
        _ => panic!("line {}: no result", number + 1),
    };
    if is_hash && hash(actual) == expected || !is_hash && actual == expected {
        return;
    }
    let same = actual
        .split(' ')
        .zip(expected.split(' '))
        .take_while(|(a, b)| a == b)
        .count();
    let rest = |text: &str| -> String {
        let rest: Vec<_> = text
            .split(' ')
            .skip(same.saturating_sub(3))
            .take(40)
            .collect();
        rest.join(" ")
    };
    panic!(
        "line {}, {scenario}, {operation:.200}\nfrom field {same} on\n   C++: {}\n  Rust: {}",
        number + 1,
        rest(expected),
        rest(actual)
    );
}

#[test]
#[cfg_attr(
    not(all(target_os = "macos", target_arch = "aarch64")),
    ignore = "the results depend on the math library and were recorded on an arm64 Mac; \
              set JPS_SIMULATION_VECTORS to a recording of this system"
)]
fn simulations_do_what_they_did_in_cpp() {
    let text = match env::var("JPS_SIMULATION_VECTORS") {
        Ok(path) => fs::read_to_string(path).unwrap(),
        Err(_) => include_str!("data/simulation_vectors.txt").to_owned(),
    };
    let mut scenario = Scenario::default();
    let mut name = "";
    let mut results = 0;
    let mut lines = text.lines().enumerate();
    while let Some((_, line)) = lines.next() {
        let mut fields = Fields(line.split_whitespace());
        match fields.next() {
            "scenario" => {
                name = line;
                scenario = Scenario::default();
            }
            "M" => scenario.model = Some(read_model(&mut fields).1),
            "iterate" => {
                let count: usize = fields.read();
                for iteration in 0..count {
                    let sim = scenario.sim.as_ref().expect("a simulation");
                    let mut actual = text_of(ok(sim.iterate()));
                    if sim.check_can_enter("").is_ok() {
                        actual += " | ";
                        actual += &text_of(everything(sim));
                    }
                    let Some(expected) = lines.next() else {
                        println!("The C++ did not return from {line}, the Rust: {actual:.200}");
                        break;
                    };
                    let operation = format!("{line}, {iteration}");
                    compare(&actual, expected, &operation, name);
                    results += 1;
                }
            }
            operation => {
                let actual = text_of(scenario.perform(operation, &mut fields));
                let Some(expected) = lines.next() else {
                    println!("The C++ did not return from {line}, the Rust: {actual:.200}");
                    break;
                };
                compare(&actual, expected, line, name);
                results += 1;
            }
        }
    }
    assert!(results > 0);
    println!("{results} results compared");
}
