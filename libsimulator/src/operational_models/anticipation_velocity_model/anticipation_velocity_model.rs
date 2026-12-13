// SPDX-License-Identifier: LGPL-3.0-or-later

use super::AnticipationVelocityModelState as State;
use crate::{
    agent_view::{AgentStep, AgentView, NeighborView},
    error::Result,
    generic_agent::GenericAgent,
    kernel::{Vector, at_offset},
    mathematics::{J_EPS, max, min},
    operational_models::{
        OperationalModel, OperationalModelState, OperationalModelType,
        agent_rng::{AgentRng, AgentRngSeeder, seeded_stream},
        operational_model::validate_no_contact,
        validate_constraint,
    },
};

#[derive(Clone, Debug)]
pub struct AnticipationVelocityModel {
    /// Add a small outward component to maintain minimum distance from walls.
    pushout_strength: f64,
    cut_off_radius: f64,
    /// Hands out the agents' random number streams.
    rng_seeder: AgentRngSeeder,
}

impl AnticipationVelocityModel {
    pub fn new(pushout_strength: f64, rng_seed: u64) -> Self {
        Self {
            pushout_strength,
            cut_off_radius: 3.0,
            rng_seeder: AgentRngSeeder::new(rng_seed),
        }
    }

    fn update_direction(
        current_state: &State,
        desired_direction: Vector,
        calculated_direction: Vector,
        dt: f64,
    ) -> Result<Vector> {
        let actual_direction = current_state.orientation;
        let updated_direction = if desired_direction.scalar_product(calculated_direction)
            * desired_direction.scalar_product(actual_direction)
            < 0.0
        {
            calculated_direction
        } else {
            // Compute the rate of change of direction (Eq. 7)
            let direction_derivative = (calculated_direction.normalized() - actual_direction)
                .guarded_division(current_state.reaction_time)?;
            actual_direction + direction_derivative * dt
        };

        Ok(updated_direction.normalized())
    }

    fn optimal_speed(
        current_state: &State,
        spacing: f64,
        time_gap: f64,
        rng: &mut AgentRng,
    ) -> f64 {
        const CREEP_SPEED: f64 = 0.01;

        let mut speed = spacing / time_gap;

        if speed.abs() < CREEP_SPEED {
            // Random shuffle: forward, backward, or stop
            speed = match rng.draw() % 3 {
                0 => CREEP_SPEED,
                1 => -CREEP_SPEED,
                _ => 0.0,
            };
        }

        min(max(speed, -CREEP_SPEED), current_state.v0)
    }

    /// How far the agent could walk along `direction` until it almost touches `neighbor`.
    fn get_spacing(
        current_state: &State,
        neighbor: &NeighborView<'_>,
        direction: Vector,
    ) -> Result<f64> {
        const BUFFER: f64 = 0.02;
        let other = neighbor.state.anticipation_velocity()?;
        let distp12 = neighbor.relative_position;
        let in_front = direction.scalar_product(distp12) >= 0.0;
        if !in_front {
            return Ok(f64::MAX);
        }

        let left = direction.rotate90_deg();
        let l = current_state.radius + other.radius + BUFFER;
        let in_corridor = left.scalar_product(distp12).abs() <= l;
        if !in_corridor {
            return Ok(f64::MAX);
        }
        Ok(distp12.norm() - l)
    }

    fn calculate_influence_direction(
        desired_direction: Vector,
        predicted_direction: Vector,
        rng: &mut AgentRng,
    ) -> Vector {
        // Eq. (5)
        let orthogonal_direction =
            Vector::new(-desired_direction.y, desired_direction.x).normalized();
        let alignment = orthogonal_direction.scalar_product(predicted_direction);
        let turn_around = if alignment.abs() < J_EPS {
            // Choose a random direction (left or right)
            rng.draw().is_multiple_of(2)
        } else {
            alignment > 0.0
        };
        if turn_around {
            -orthogonal_direction
        } else {
            orthogonal_direction
        }
    }

    fn neighbor_repulsion(
        current_state: &State,
        desired_direction: Vector,
        neighbor: &NeighborView<'_>,
        rng: &mut AgentRng,
    ) -> Result<Vector> {
        const ALIGNMENT_BASE: f64 = 1.0;
        const ALIGNMENT_WEIGHT: f64 = 0.5;

        let neighbor_state = neighbor.state.anticipation_velocity()?;

        let distp12 = neighbor.relative_position;
        let (distance, ep12) = distp12.norm_and_normalized();
        let adjusted_dist = distance - (current_state.radius + neighbor_state.radius);

        // Pedestrian movement and desired directions
        let e1 = current_state.orientation;
        let d1 = desired_direction;
        let e2 = neighbor_state.orientation;

        // Check perception range (Eq. 1)
        let in_perception_range = d1.scalar_product(ep12) >= 0.0 || e1.scalar_product(ep12) >= 0.0;
        if !in_perception_range {
            return Ok(Vector::ZERO);
        }

        let s_gap = (current_state.velocity - neighbor_state.velocity).scalar_product(ep12)
            * current_state.anticipation_time;
        let r_dist = max(adjusted_dist - s_gap, 0.0);

        // Interaction strength (Eq. 3 & 4)
        let alignment_factor = ALIGNMENT_BASE + ALIGNMENT_WEIGHT * (1.0 - d1.scalar_product(e2));
        let interaction_strength = current_state.strength_neighbor_repulsion
            * alignment_factor
            * (-r_dist / current_state.range_neighbor_repulsion).exp();
        // e_ij(t+ta)
        let newep12 = distp12 + neighbor_state.velocity * neighbor_state.anticipation_time;

        let influence_direction = Self::calculate_influence_direction(d1, newep12, rng);
        Ok(influence_direction * interaction_strength)
    }

    fn handle_wall_avoidance(
        &self,
        direction: Vector,
        current_state: &State,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let critical_wall_distance = current_state.wall_buffer_distance + current_state.radius;

        let mut modified_direction = direction;
        for wall in step.walls_ahead(direction * critical_wall_distance, critical_wall_distance)? {
            if wall.distance >= critical_wall_distance {
                continue;
            }
            let dot_product = modified_direction.scalar_product(wall.normal);

            if dot_product < 0.0 {
                // Direction points into wall - need to project it out
                // Remove the component pointing into the wall
                let projected_direction = modified_direction - wall.normal * dot_product;
                modified_direction = projected_direction + wall.normal * self.pushout_strength;
            }
        }

        // Renormalize to maintain speed
        Ok(modified_direction.normalized())
    }
}

impl OperationalModel for AnticipationVelocityModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::AnticipationVelocityModel
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let current_state = current.anticipation_velocity()?;
        let next_state = next.anticipation_velocity_mut()?;
        let rng = seeded_stream(&mut next_state.rng, self.model_type())?;
        // Exclude occluded and self agents
        let neighborhood =
            step.other_agents_in_range_if(self.cut_off_radius, |n| step.no_geometry_between(n))?;

        let desired_direction = step.route_orientation();
        let mut neighbor_repulsion = Vector::ZERO;
        for neighbor in &neighborhood {
            neighbor_repulsion +=
                Self::neighbor_repulsion(current_state, desired_direction, neighbor, rng)?;
        }

        let mut direction = (desired_direction + neighbor_repulsion).normalized();
        if direction == Vector::ZERO {
            direction = current_state.orientation;
        }

        direction = Self::update_direction(current_state, desired_direction, direction, step.dt)?;
        let mut spacing = f64::MAX;
        for neighbor in &neighborhood {
            spacing = min(
                spacing,
                Self::get_spacing(current_state, neighbor, direction)?,
            );
        }

        let mut optimal_speed =
            Self::optimal_speed(current_state, spacing, current_state.time_gap, rng);
        // Wall sliding behavior
        direction = self.handle_wall_avoidance(direction, current_state, step)?;
        if optimal_speed < 0.0 {
            // Backing up must not move the agent closer than its radius to a wall behind it.
            let step_back = direction * (optimal_speed * step.dt);
            let look_back = step_back.normalized() * (current_state.radius + step_back.norm());
            for wall in step.walls_ahead(look_back, current_state.radius)? {
                let dist = wall.segment.dist_to(at_offset(step_back));
                if dist <= current_state.radius && dist < wall.distance {
                    optimal_speed = 0.0;
                    break;
                }
            }
        }

        let velocity = direction * optimal_speed;
        next_state.orientation = direction;
        next_state.velocity = velocity;
        Ok(velocity * step.dt)
    }

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()> {
        let state = agent.state.anticipation_velocity()?;
        for (value, min, max, name, exclude_min) in [
            (state.radius, 0.0, 2.0, "radius", true),
            (
                state.strength_neighbor_repulsion,
                0.0,
                20.0,
                "strengthNeighborRepulsion",
                false,
            ),
            (
                state.range_neighbor_repulsion,
                0.0,
                5.0,
                "rangeNeighborRepulsion",
                true,
            ),
            (
                state.wall_buffer_distance,
                0.0,
                1.0,
                "wallBufferDistance",
                false,
            ),
            (state.v0, 0.0, 10.0, "v0", false),
            (state.time_gap, 0.0, 10.0, "timeGap", true),
            (state.anticipation_time, 0.0, 5.0, "anticipationTime", false),
            (state.reaction_time, 0.0, 1.0, "reactionTime", true),
        ] {
            validate_constraint(value, min, max, name, exclude_min)?;
        }
        validate_no_contact(agent, view, state.radius, |other| {
            Ok(other.anticipation_velocity()?.radius)
        })
    }

    fn seed_agent_state(&mut self, state: &mut OperationalModelState) -> Result<()> {
        state.anticipation_velocity_mut()?.rng = Some(self.rng_seeder.next_stream());
        Ok(())
    }
}
