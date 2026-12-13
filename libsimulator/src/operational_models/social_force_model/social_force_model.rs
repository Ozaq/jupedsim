// SPDX-License-Identifier: LGPL-3.0-or-later

use super::SocialForceModelState as State;
use crate::{
    agent_view::{AgentStep, AgentView, NeighborView, WallView},
    error::{Error, Result},
    fmt::FmtDouble,
    generic_agent::GenericAgent,
    kernel::{Point, Vector},
    operational_models::{
        OperationalModel, OperationalModelState, OperationalModelType,
        operational_model::validate_limited_overlap,
    },
};

/// How far ahead to look for a wall. The obstacle force decays with `force_distance` (0.08 m by
/// default), so a wall this far off contributes "nothing".
const WALL_SEARCH_RADIUS: f64 = 4.0;
/// How far beyond the body the side lines run, in units of `force_distance`. A wall just outside
/// them pushes with at most exp(-5) of the strength at contact.
const WALL_MARGIN_IN_RANGES: f64 = 5.0;

/// Accepts NaN.
fn validate_positive(value: f64, name: &str) -> Result<()> {
    if value <= 0.0 {
        return Err(Error::InvalidValue(format!(
            "Model constraint violation: {name} {} not in allowed range, {name} needs to be \
             positive",
            FmtDouble(value),
        )));
    }
    Ok(())
}

/// Accepts NaN.
fn validate_not_negative(value: f64, name: &str) -> Result<()> {
    if value < 0.0 {
        return Err(Error::InvalidValue(format!(
            "Model constraint violation: {name} {} not in allowed range, {name} must not be \
             negative",
            FmtDouble(value),
        )));
    }
    Ok(())
}

#[derive(Clone, Debug)]
pub struct SocialForceModel {
    cut_off_radius: f64,
    /// k
    body_force: f64,
    /// kappa
    friction: f64,
}

impl SocialForceModel {
    pub fn new(body_force: f64, friction: f64) -> Self {
        Self {
            cut_off_radius: 2.5,
            body_force,
            friction,
        }
    }

    /// Driving force acting on an agent walking along `e0`.
    fn driving_force(current_state: &State, e0: Vector) -> Result<Vector> {
        (e0 * current_state.desired_speed - current_state.velocity)
            .guarded_division(current_state.reaction_time)
    }

    /// Repulsive force acting on an agent from `neighbor`.
    fn agent_force(&self, current_state: &State, neighbor: &NeighborView<'_>) -> Result<Vector> {
        let other = neighbor.state.social_force()?;
        let total_radius = current_state.radius + other.radius;

        Ok(self.force_from_separation(
            -neighbor.relative_position,
            current_state.agent_scale,
            current_state.force_distance,
            total_radius,
            other.velocity - current_state.velocity,
        ))
    }

    /// Repulsive force acting on an agent from `wall`.
    fn obstacle_force(&self, current_state: &State, wall: &WallView) -> Vector {
        self.force_from_separation(
            Point::ORIGIN - wall.closest_point,
            current_state.obstacle_scale,
            current_state.force_distance,
            current_state.radius,
            -current_state.velocity,
        )
    }

    /// Repulsive force along `separation`, the vector pointing from where the force originates to
    /// where it acts.
    ///
    /// `a`: state scale, `b`: force distance, `velocity`: velocity difference
    fn force_from_separation(
        &self,
        separation: Vector,
        a: f64,
        b: f64,
        radius: f64,
        velocity: Vector,
    ) -> Vector {
        // todo reduce range of force to 180 degrees
        let dist = separation.norm();
        let mut pushing_force_length = Self::pushing_force_length(a, b, radius, dist);
        let mut friction_force_length = 0.0;
        let n_ij = separation.normalized();
        let tangent = n_ij.rotate90_deg();
        if dist < radius {
            pushing_force_length += self.body_force * (radius - dist);
            friction_force_length =
                self.friction * (radius - dist) * velocity.scalar_product(tangent);
        }
        n_ij * pushing_force_length + tangent * friction_force_length
    }

    /// Length of the pushing force between two points `distance` apart.
    ///
    /// `a`: state scale, `b`: force distance, `r`: radius
    fn pushing_force_length(a: f64, b: f64, r: f64, distance: f64) -> f64 {
        a * ((r - distance) / b).exp()
    }
}

impl OperationalModel for SocialForceModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::SocialForce
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let current_state = current.social_force()?;
        let mut forces = Self::driving_force(current_state, step.route_orientation())?;

        let neighborhood =
            step.other_agents_in_range_if(self.cut_off_radius, |n| step.no_geometry_between(n))?;
        let mut f_rep = Vector::ZERO;
        for neighbor in &neighborhood {
            f_rep += self.agent_force(current_state, neighbor)?;
        }
        forces += f_rep.guarded_division(current_state.mass)?;
        let mut obstacle_f = Vector::ZERO;
        for wall in step.walls_ahead(
            (current_state.velocity + forces * step.dt).normalized() * WALL_SEARCH_RADIUS,
            current_state.radius + WALL_MARGIN_IN_RANGES * current_state.force_distance,
        )? {
            obstacle_f += self.obstacle_force(current_state, &wall);
        }
        forces += obstacle_f.guarded_division(current_state.mass)?;

        let velocity = current_state.velocity + forces * step.dt;
        next.social_force_mut()?.velocity = velocity;
        Ok(velocity * step.dt)
    }

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()> {
        // none of these constraint are given by the paper but are useful to create a simulation
        // that does not break immediately
        let state = agent.state.social_force()?;
        validate_positive(state.mass, "mass")?;
        validate_not_negative(state.desired_speed, "desired speed")?;
        validate_positive(state.reaction_time, "reaction time")?;
        validate_not_negative(state.radius, "radius")?;
        validate_limited_overlap(agent, view, state.radius)
    }
}
