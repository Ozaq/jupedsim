// SPDX-License-Identifier: LGPL-3.0-or-later

use std::f64::consts::PI;

use super::MotivationCollisionFreeSpeedModelState as State;
use crate::{
    agent_view::{AgentStep, AgentView, NeighborView, WallView},
    error::Result,
    generic_agent::GenericAgent,
    kernel::{Vector, at_offset},
    mathematics::{clamp, max, min},
    operational_models::{
        OperationalModel, OperationalModelState, OperationalModelType,
        operational_model::validate_no_contact, validate_constraint,
    },
};

/// Numeric lower bound to avoid division by zero in range terms.
const EPS: f64 = 1e-6;
/// Smooths left/right sign near centerline to reduce heading flips.
const SIDE_EPS: f64 = 0.05;
/// Blends move-direction spacing with goal-direction spacing.
const SPACING_BLEND_WEIGHT: f64 = 0.15;
/// Heading relaxation timescale in seconds for temporal smoothing.
const TAU_THETA: f64 = 0.3;
/// Deterministic tiny reverse floor in m/s to release local blockages.
const MIN_REVERSE_SPEED: f64 = -0.01;
/// How far ahead to look for a wall. The repulsion decays with `range_geometry_repulsion` (0.02 m
/// by default), so a wall this far off contributes "nothing".
const WALL_SEARCH_RADIUS: f64 = 4.0;
/// How far beyond the body the side lines run, in units of `range_geometry_repulsion`. A wall
/// just outside them pushes with at most exp(-5) of the strength at contact.
const WALL_MARGIN_IN_RANGES: f64 = 5.0;

/// The angle by which the neighbors ahead turn the agent away from `reference_direction`.
fn neighbor_influence(
    neighborhood: &[NeighborView<'_>],
    reference_direction: Vector,
    current_state: &State,
) -> f64 {
    let range_x = max(
        EPS,
        current_state.range_neighbor_repulsion * current_state.range_x_scale,
    );
    let range_y = max(
        EPS,
        current_state.range_neighbor_repulsion * current_state.range_y_scale,
    );
    let theta_max = clamp(
        current_state.strength_neighbor_repulsion,
        0.0,
        current_state.theta_max_upper_bound,
    );

    let mut best_influence = 0.0;
    let mut best_weight = 0.0;
    for neighbor in neighborhood {
        let relative = neighbor.relative_position;
        let x = reference_direction.scalar_product(relative);
        if x <= 0.0 {
            continue;
        }

        let signed_lateral = reference_direction.cross_product(relative);
        let y = signed_lateral.abs();
        let longitudinal_weight = (-x / range_x).exp();
        let lateral_weight = (-y / range_y).exp();
        let weight = longitudinal_weight * lateral_weight;
        if weight > best_weight {
            best_weight = weight;
            best_influence = -weight * (signed_lateral / (signed_lateral.abs() + SIDE_EPS));
        }
    }

    theta_max * best_influence.tanh()
}

#[derive(Clone, Debug)]
pub struct MotivationCollisionFreeSpeedModel {
    cut_off_radius: f64,
}

impl Default for MotivationCollisionFreeSpeedModel {
    fn default() -> Self {
        Self {
            cut_off_radius: 3.0,
        }
    }
}

impl MotivationCollisionFreeSpeedModel {
    pub fn new() -> Self {
        Self::default()
    }

    fn optimal_speed(current_state: &State, spacing: f64, time_gap: f64) -> f64 {
        let effective_spacing = spacing - current_state.agent_buffer;
        min(
            max(effective_spacing / time_gap, MIN_REVERSE_SPEED),
            current_state.v0,
        )
    }

    /// How far the agent could walk along `direction` until it touches `neighbor`.
    fn get_spacing(
        current_state: &State,
        neighbor: &NeighborView<'_>,
        direction: Vector,
    ) -> Result<f64> {
        let other = neighbor.state.motivation_collision_free_speed()?;
        let distp12 = neighbor.relative_position;
        if direction.scalar_product(distp12) < 0.0 {
            return Ok(f64::MAX);
        }

        let left = direction.rotate90_deg();
        let l = current_state.radius + other.radius;
        let in_corridor = left.scalar_product(distp12).abs() <= l;
        if !in_corridor {
            return Ok(f64::MAX);
        }
        Ok(distp12.norm() - l)
    }

    fn boundary_repulsion(current_state: &State, boundary: &WallView) -> Vector {
        let l = current_state.radius;
        let r_iw = -current_state.strength_geometry_repulsion
            * ((l - boundary.distance) / current_state.range_geometry_repulsion).exp();
        -boundary.normal * r_iw // The repulsion points away from the agent
    }
}

impl OperationalModel for MotivationCollisionFreeSpeedModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::MotivationCollisionFreeSpeed
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let current_state = current.motivation_collision_free_speed()?;
        let neighborhood =
            step.other_agents_in_range_if(self.cut_off_radius, |n| step.no_geometry_between(n))?;

        // The final direction depends on the repulsion, so look along the current orientation.
        let mut boundary_repulsion = Vector::ZERO;
        for wall in step.walls_ahead(
            current_state.orientation * WALL_SEARCH_RADIUS,
            current_state.radius + WALL_MARGIN_IN_RANGES * current_state.range_geometry_repulsion,
        )? {
            boundary_repulsion += Self::boundary_repulsion(current_state, &wall);
        }

        let desired_direction = step.route_orientation();
        let mut reference_direction = (desired_direction + boundary_repulsion).normalized();
        if reference_direction == Vector::ZERO {
            reference_direction = current_state.orientation;
        }

        let heading_target = neighbor_influence(&neighborhood, reference_direction, current_state);
        let alpha = clamp(step.dt / TAU_THETA, 0.0, 1.0);
        let heading_angle =
            current_state.heading_angle + alpha * (heading_target - current_state.heading_angle);
        let mut direction = reference_direction
            .rotate(heading_angle.cos(), heading_angle.sin())
            .normalized();
        if direction == Vector::ZERO {
            direction = reference_direction;
        }

        let closest_spacing_towards = |towards: Vector| -> Result<f64> {
            let mut spacing = f64::MAX;
            for neighbor in &neighborhood {
                spacing = min(
                    spacing,
                    Self::get_spacing(current_state, neighbor, towards)?,
                );
            }
            Ok(spacing)
        };

        let spacing_move = closest_spacing_towards(direction)?;
        let goal_direction = if desired_direction == Vector::ZERO {
            reference_direction
        } else {
            desired_direction
        };
        let spacing_goal = closest_spacing_towards(goal_direction)?;

        let spacing =
            spacing_move * (1.0 - SPACING_BLEND_WEIGHT) + spacing_goal * SPACING_BLEND_WEIGHT;

        let mut optimal_speed = Self::optimal_speed(current_state, spacing, current_state.time_gap);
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
        let next_state = next.motivation_collision_free_speed_mut()?;
        next_state.orientation = direction;
        next_state.heading_angle = heading_angle;
        Ok(velocity * step.dt)
    }

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()> {
        let state = agent.state.motivation_collision_free_speed()?;
        validate_constraint(state.radius, 0.0, 2.0, "radius", true)?;
        for (value, min, max, name) in [
            (state.v0, 0.0, 10.0, "v0"),
            (state.time_gap, 0.1, 10.0, "timeGap"),
            (
                state.strength_neighbor_repulsion,
                0.0,
                f64::MAX,
                "strengthNeighborRepulsion",
            ),
            (
                state.range_neighbor_repulsion,
                0.01,
                f64::MAX,
                "rangeNeighborRepulsion",
            ),
            (
                state.strength_geometry_repulsion,
                0.0,
                f64::MAX,
                "strengthGeometryRepulsion",
            ),
            (
                state.range_geometry_repulsion,
                0.01,
                f64::MAX,
                "rangeGeometryRepulsion",
            ),
            (state.range_x_scale, 0.01, f64::MAX, "rangeXScale"),
            (state.range_y_scale, 0.01, f64::MAX, "rangeYScale"),
            (state.theta_max_upper_bound, 0.0, PI, "thetaMaxUpperBound"),
            (state.agent_buffer, 0.0, 100.0, "agentBuffer"),
        ] {
            validate_constraint(value, min, max, name, false)?;
        }
        validate_no_contact(agent, view, state.radius, |other| {
            Ok(other.motivation_collision_free_speed()?.radius)
        })
    }
}
