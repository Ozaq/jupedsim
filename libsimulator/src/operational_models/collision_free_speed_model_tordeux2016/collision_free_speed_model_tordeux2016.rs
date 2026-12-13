// SPDX-License-Identifier: LGPL-3.0-or-later

use super::CollisionFreeSpeedModelTordeux2016State as State;
use crate::{
    agent_view::{AgentStep, AgentView, NeighborView, WallView},
    error::Result,
    generic_agent::GenericAgent,
    kernel::Vector,
    mathematics::{max, min},
    operational_models::{
        OperationalModel, OperationalModelState, OperationalModelType,
        operational_model::validate_no_contact, validate_constraint,
    },
};

/// How far ahead to look for a wall. The repulsion decays with `range_geometry_repulsion`, 0.02 m by
/// default, so
/// a wall this far off contributes "nothing".
const WALL_SEARCH_RADIUS: f64 = 4.0;
/// How far beyond the body the side lines run, in units of `range_geometry_repulsion`. A wall
/// just outside them pushes with at most exp(-5) of the strength at contact.
const WALL_MARGIN_IN_RANGES: f64 = 5.0;

#[derive(Clone, Debug)]
pub struct CollisionFreeSpeedModelTordeux2016 {
    cut_off_radius: f64,
    strength_neighbor_repulsion: f64,
    range_neighbor_repulsion: f64,
    strength_geometry_repulsion: f64,
    range_geometry_repulsion: f64,
}

impl CollisionFreeSpeedModelTordeux2016 {
    pub fn new(
        strength_neighbor_repulsion: f64,
        range_neighbor_repulsion: f64,
        strength_geometry_repulsion: f64,
        range_geometry_repulsion: f64,
    ) -> Self {
        Self {
            cut_off_radius: 3.0,
            strength_neighbor_repulsion,
            range_neighbor_repulsion,
            strength_geometry_repulsion,
            range_geometry_repulsion,
        }
    }

    fn optimal_speed(current_state: &State, spacing: f64, time_gap: f64) -> f64 {
        min(max(spacing / time_gap, 0.0), current_state.v0)
    }

    /// How far the agent could walk along `direction` until it touches `neighbor`.
    fn get_spacing(
        current_state: &State,
        neighbor: &NeighborView<'_>,
        direction: Vector,
    ) -> Result<f64> {
        let other = neighbor.state.collision_free_speed_tordeux2016()?;
        let distp12 = neighbor.relative_position;
        let in_front = direction.scalar_product(distp12) >= 0.0;
        if !in_front {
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

    fn neighbor_repulsion(
        &self,
        current_state: &State,
        neighbor: &NeighborView<'_>,
    ) -> Result<Vector> {
        let other = neighbor.state.collision_free_speed_tordeux2016()?;
        let (distance, direction) = neighbor.relative_position.norm_and_normalized();
        let l = current_state.radius + other.radius;
        Ok(direction
            * -(self.strength_neighbor_repulsion
                * ((l - distance) / self.range_neighbor_repulsion).exp()))
    }

    fn boundary_repulsion(&self, current_state: &State, boundary: &WallView) -> Vector {
        let l = current_state.radius;
        let r_iw = -self.strength_geometry_repulsion
            * ((l - boundary.distance) / self.range_geometry_repulsion).exp();
        -boundary.normal * r_iw // The repulsion points away from the agent
    }
}

impl OperationalModel for CollisionFreeSpeedModelTordeux2016 {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::CollisionFreeSpeedTordeux2016
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let current_state = current.collision_free_speed_tordeux2016()?;
        let neighborhood =
            step.other_agents_in_range_if(self.cut_off_radius, |n| step.no_geometry_between(n))?;

        let mut neighbor_repulsion = Vector::ZERO;
        for neighbor in &neighborhood {
            neighbor_repulsion += self.neighbor_repulsion(current_state, neighbor)?;
        }

        let desired_direction = step.route_orientation();
        // The orientation along `v`; where `v` has no direction, the current one.
        let orientation_along = |v: Vector| {
            let heading = v.normalized();
            if heading == Vector::ZERO {
                current_state.orientation
            } else {
                heading
            }
        };
        let mut boundary_repulsion = Vector::ZERO;
        for wall in step.walls_ahead(
            orientation_along(desired_direction + neighbor_repulsion) * WALL_SEARCH_RADIUS,
            current_state.radius + WALL_MARGIN_IN_RANGES * self.range_geometry_repulsion,
        )? {
            boundary_repulsion += self.boundary_repulsion(current_state, &wall);
        }

        let direction =
            orientation_along(desired_direction + neighbor_repulsion + boundary_repulsion);
        let mut spacing = f64::MAX;
        for neighbor in &neighborhood {
            spacing = min(
                spacing,
                Self::get_spacing(current_state, neighbor, direction)?,
            );
        }

        let optimal_speed = Self::optimal_speed(current_state, spacing, current_state.time_gap);
        let velocity = direction * optimal_speed;
        next.collision_free_speed_tordeux2016_mut()?.orientation = direction;
        Ok(velocity * step.dt)
    }

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()> {
        let state = agent.state.collision_free_speed_tordeux2016()?;
        validate_constraint(state.radius, 0.0, 2.0, "radius", true)?;
        validate_constraint(state.v0, 0.0, 10.0, "v0", false)?;
        validate_constraint(state.time_gap, 0.1, 10.0, "timeGap", false)?;
        validate_no_contact(agent, view, state.radius, |other| {
            Ok(other.collision_free_speed_tordeux2016()?.radius)
        })
    }
}
