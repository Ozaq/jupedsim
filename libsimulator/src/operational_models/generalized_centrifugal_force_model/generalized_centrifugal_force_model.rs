// SPDX-License-Identifier: LGPL-3.0-or-later

use super::GeneralizedCentrifugalForceModelState as State;
use crate::{
    agent_view::{AgentStep, AgentView, NeighborView, WallView},
    ellipse::Ellipse,
    error::{Error, Result},
    fmt::{FmtDouble, FmtFixed},
    generic_agent::GenericAgent,
    kernel::{Point, Vector, at_offset, distance},
    log_error, log_warning,
    mathematics::{J_EPS, hermite_interp, max, mollify_e0},
    operational_models::{
        OperationalModel, OperationalModelState, OperationalModelType, validate_constraint,
    },
};

/// How far ahead to look for a wall. The force reaches `max_geometry_interaction_distance` beyond
/// the agent's ellipse, 3.4 m with the default parameters. Use the 4m default of previous impl.
const WALL_SEARCH_RADIUS: f64 = 4.0;

#[derive(Clone, Debug)]
pub struct GeneralizedCentrifugalForceModel {
    /// TODO (MC) check this free parameter
    cut_off_radius: f64,
    strength_neighbor_repulsion: f64,
    strength_geometry_repulsion: f64,
    max_neighbor_interaction_distance: f64,
    max_geometry_interaction_distance: f64,
    max_neighbor_interpolation_distance: f64,
    max_geometry_interpolation_distance: f64,
    max_neighbor_repulsion_force: f64,
    max_geometry_repulsion_force: f64,
}

impl GeneralizedCentrifugalForceModel {
    pub fn new(
        strength_neighbor_repulsion: f64,
        strength_geometry_repulsion: f64,
        max_neighbor_interaction_distance: f64,
        max_geometry_interaction_distance: f64,
        max_neighbor_interpolation_distance: f64,
        max_geometry_interpolation_distance: f64,
        max_neighbor_repulsion_force: f64,
        max_geometry_repulsion_force: f64,
    ) -> Self {
        Self {
            cut_off_radius: 4.0,
            strength_neighbor_repulsion,
            strength_geometry_repulsion,
            max_neighbor_interaction_distance,
            max_geometry_interaction_distance,
            max_neighbor_interpolation_distance,
            max_geometry_interpolation_distance,
            max_neighbor_repulsion_force,
            max_geometry_repulsion_force,
        }
    }

    /// Driving force (v0 - v) / tau.
    ///
    /// `orientation_to_target`: direction towards the next target, zero once arrived
    ///
    /// Returns the smoothed desired direction as well, `None` if the agent has arrived.
    fn force_driv(
        current_state: &State,
        orientation_to_target: Vector,
        mass: f64,
        tau: f64,
        delta_t: f64,
    ) -> Result<(Vector, Option<Vector>)> {
        let smoothed = (orientation_to_target != Vector::ZERO).then(|| {
            mollify_e0(
                orientation_to_target,
                delta_t,
                current_state.orientation_delay,
                current_state.e0,
            )
        });
        let e0 = smoothed.unwrap_or(current_state.e0);
        let f_driv = ((e0 * current_state.v0 - (current_state.orientation * current_state.speed))
            * mass)
            .guarded_division(tau)?;
        Ok((f_driv, smoothed))
    }

    /// Repulsive force between two pedestrians according to the Generalized Centrifugal Force
    /// Model (chraibi2010a): on the agent, from `neighbor`.
    fn force_rep_ped(&self, current_state: &State, neighbor: &NeighborView<'_>) -> Result<Vector> {
        let neighbor_state = neighbor.state.generalized_centrifugal_force()?;
        // x- and y-coordinate of the distance between p1 and p2
        let distp12 = neighbor.relative_position;
        let vp1 = current_state.orientation * current_state.speed; // v Ped1
        let vp2 = neighbor_state.orientation * neighbor_state.speed; // v Ped2
        let dist_eff = Self::agent_to_agent_spacing(current_state, neighbor)?;
        let agent1_mass = current_state.mass;

        //          smax    dist_intpol_left      dist_intpol_right       dist_eff_max
        //       ----|-------------|--------------------------|--------------|----
        //       5   |     4       |            3             |      2       | 1

        // If the pedestrian is outside the cutoff distance, the force is zero.
        if dist_eff >= self.max_neighbor_interaction_distance {
            return Ok(Vector::ZERO);
        }

        // for performance reasons, it is assumed that this distance is about 50 cm
        let mindist = 0.5;
        // lower cut-off for Frep (modCFM)
        let dist_intpol_left = mindist + self.max_neighbor_interpolation_distance;
        // upper cut-off for Frep (modCFM)
        let dist_intpol_right =
            self.max_neighbor_interaction_distance - self.max_neighbor_interpolation_distance;
        // max overlapping
        let smax = mindist - self.max_neighbor_interpolation_distance;

        // todo: runtime normsquare?
        if !(distp12.norm() >= J_EPS) {
            log_warning!(
                "Distance between two pedestrians is small ({}<{}). Force can not be calculated.",
                FmtDouble(distp12.norm()),
                FmtDouble(J_EPS)
            )?;
            // Parameter values are not chosen wisely --> unrealistic overlaping ... ignore.
            return Ok(Vector::ZERO);
        }
        // x- and y-coordinate of the normalized vector between p1 and p2
        let ep12 = distp12.normalized();
        let tmp = (vp1 - vp2).scalar_product(ep12); // < v_ij , e_ij >
        let v_ij = 0.5 * (tmp + tmp.abs());
        let tmp2 = vp1.scalar_product(ep12); // < v_i , e_ij >

        // todo: runtime normsquare?
        let k_ij = if vp1.norm() < J_EPS {
            0.0
        } else {
            let bla = tmp2 + tmp2.abs();
            let k_ij = 0.25 * bla * bla / vp1.scalar_product(vp1); // squared
            if k_ij < J_EPS * J_EPS {
                return Ok(Vector::ZERO);
            }
            k_ij
        };

        // Nu: 0=CFM, 0.28=modifCFM;
        let nom = self.strength_neighbor_repulsion * current_state.v0 + v_ij;
        let nom = nom * nom; // nominator of Frep

        let k_ij = k_ij.sqrt();
        if dist_eff <= smax {
            // 5
            let f = -agent1_mass * k_ij * nom / dist_intpol_left;
            return Ok(ep12 * self.max_neighbor_repulsion_force * f);
        }

        //          smax    dist_intpol_left           dist_intpol_right       dist_eff_max
        //           ----|-------------|--------------------------|--------------|----
        //           5   |     4       |            3             |      2       | 1
        let f_rep = if dist_eff >= dist_intpol_right {
            // 2
            let f = -agent1_mass * k_ij * nom / dist_intpol_right; // abs(NR-Dv(i)+Sa)
            let f1 = -f / dist_intpol_right;
            let px = hermite_interp(
                dist_eff,
                dist_intpol_right,
                self.max_neighbor_interaction_distance,
                f,
                0.0,
                f1,
                0.0,
            );
            ep12 * px
        } else if dist_eff >= dist_intpol_left {
            // 3
            let f = -agent1_mass * k_ij * nom / dist_eff.abs(); // abs(NR-Dv(i)+Sa)
            ep12 * f
        } else {
            // 4
            let f = -agent1_mass * k_ij * nom / dist_intpol_left;
            let f1 = -f / dist_intpol_left;
            let px = hermite_interp(
                dist_eff,
                smax,
                dist_intpol_left,
                self.max_neighbor_repulsion_force * f,
                f,
                0.0,
                f1,
            );
            ep12 * px
        };
        if f_rep.x.is_nan() || f_rep.y.is_nan() {
            log_error!(
                "NAN return distp12 {distp12} Frep={f_rep} K_ij={}",
                FmtFixed(k_ij)
            )?;
        }
        Ok(f_rep)
    }

    fn force_rep_wall(&self, current_state: &State, wall: &WallView) -> Vector {
        let w = wall.segment;

        // ignore walls smaller than 10 cm
        if w.length_square() < 0.01 {
            return Vector::ZERO;
        }
        // Push only orthogonally: skip walls whose closest point is an end point, not the foot of
        // the perpendicular from the agent.
        if (w.p1 - w.p2)
            .scalar_product(Point::ORIGIN - wall.closest_point)
            .abs()
            > J_EPS
        {
            return Vector::ZERO;
        }
        let mind = 0.5; // for performance reasons this distance is assumed to be constant
        // normal component of the velocity on the wall
        let vn = w.normal_comp(current_state.orientation * current_state.speed);
        self.force_rep_stat_point(current_state, wall.closest_point - Point::ORIGIN, mind, vn)
    }

    /// Repulsive force on an agent from the static point `p`.
    ///
    /// - `p`: the point, relative to the agent
    /// - `l`: distance the near-field interpolation is centred on (see
    ///   [`Self::force_interpolation`])
    /// - `vn`: normal component of the agent's velocity towards the obstacle
    // TODO: use effective DistanceToEllipse and simplify this function.
    fn force_rep_stat_point(&self, current_state: &State, p: Vector, l: f64, vn: f64) -> Vector {
        // TODO(kkratz): this will fail for speed 0.
        // I think the code can be rewritten to account for orientation and speed separately
        let v = current_state.orientation * current_state.speed;
        let d = p.norm(); // distance between the centre of ped and point p
        let e = ellipse_of(current_state);

        if d < J_EPS {
            return Vector::ZERO;
        }
        let e_ij = p / d; // x- and y-coordinate of the normalized vector between ped and p
        let tmp = v.scalar_product(e_ij); // < v_i , e_ij >;
        let bla = tmp + tmp.abs();
        // p is not ahead of the agent
        if bla == 0.0 {
            return Vector::ZERO;
        }
        if v.x.abs() < J_EPS && v.y.abs() < J_EPS {
            return Vector::ZERO;
        }
        let k_ij = 0.5 * bla / v.norm();
        // p is relative to the agent, the centre of its ellipse, so only the rotation remains.
        let pin_e = p.rotate(current_state.orientation.x, -current_state.orientation.y);
        let v0 = current_state.v0;
        let r = e.point_on_ellipse(
            pin_e,
            current_state.speed / v0,
            Point::ORIGIN,
            current_state.speed,
            current_state.orientation,
        );
        self.force_interpolation(v0, k_ij, e_ij, vn, d, distance(r, Point::ORIGIN), l)
    }

    fn force_interpolation(
        &self,
        v0: f64,
        k_ij: f64,
        e: Vector,
        vn: f64,
        d: f64,
        r: f64,
        l: f64,
    ) -> Vector {
        let nominator = self.strength_geometry_repulsion * v0 + vn;
        let nominator = nominator * (nominator * k_ij);
        // max overlapping radius
        let smax = l - self.max_geometry_interpolation_distance;
        let dist_intpol_left = l + self.max_geometry_interpolation_distance; // r_eps
        let dist_intpol_right =
            self.max_geometry_interaction_distance - self.max_geometry_interpolation_distance;

        let dist_eff = d - r;

        //         smax    dist_intpol_left      dist_intpol_right       dist_eff_max
        //           ----|-------------|--------------------------|--------------|----
        //       5   |     4       |            3             |      2       | 1

        if dist_eff >= self.max_geometry_interaction_distance {
            // 1
            return Vector::ZERO;
        }

        if dist_eff <= smax + r {
            // 5
            return e * -self.max_geometry_repulsion_force;
        }

        // f: function value, f1: its derivative at the interpolation point
        if dist_eff > dist_intpol_right {
            // 2
            let f = -nominator / dist_intpol_right;
            let f1 = -f / dist_intpol_right; // nominator / (dist_intpol_right^2) = derivativ of f
            let px = hermite_interp(
                dist_eff,
                dist_intpol_right,
                self.max_geometry_interaction_distance,
                f,
                0.0,
                f1,
                0.0,
            );
            e * px
        } else if dist_eff >= dist_intpol_left {
            // 3
            let f = -nominator / dist_eff.abs(); // devided by abs f the effective distance
            e * f
        } else {
            // 4 d > smax FIXME
            let f = -nominator / dist_intpol_left;
            let f1 = -f / dist_intpol_left;
            let px = hermite_interp(
                dist_eff,
                smax,
                dist_intpol_left,
                self.max_geometry_repulsion_force * f,
                f,
                0.0,
                f1,
            );
            e * px
        }
    }

    fn agent_to_agent_spacing(current_state: &State, neighbor: &NeighborView<'_>) -> Result<f64> {
        let neighbor_state = neighbor.state.generalized_centrifugal_force()?;
        // Avoid division by zero by setting scale to 1 when v0 is 0
        let scale_of = |state: &State| {
            if state.v0 == 0.0 {
                1.0
            } else {
                state.speed / state.v0
            }
        };

        // The ellipse distance is translation invariant, so we evaluate it in the frame of the
        // agent that asked, which sits at the origin.
        Ok(ellipse_of(current_state).effective_distance_to_ellipse(
            &ellipse_of(neighbor_state),
            Point::ORIGIN,
            at_offset(neighbor.relative_position),
            scale_of(current_state),
            scale_of(neighbor_state),
            current_state.speed,
            neighbor_state.speed,
            current_state.orientation,
            neighbor_state.orientation,
        ))
    }
}

fn ellipse_of(state: &State) -> Ellipse {
    Ellipse {
        av: state.av,
        amin: state.a_min,
        bmax: state.b_max,
        bmin: state.b_min,
    }
}

impl OperationalModel for GeneralizedCentrifugalForceModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::GeneralizedCentrifugalForce
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let current_state = current.generalized_centrifugal_force()?;
        let neighborhood =
            step.other_agents_in_range_if(self.cut_off_radius, |n| step.no_geometry_between(n))?;
        let mut f_rep = Vector::ZERO;
        for neighbor in &neighborhood {
            f_rep += self.force_rep_ped(current_state, neighbor)?;
        }

        let (fd, e0) = Self::force_driv(
            current_state,
            step.route_orientation(),
            current_state.mass,
            current_state.tau,
            step.dt,
        )?;

        let mut repwall = Vector::ZERO;
        let velocity_without_walls = (current_state.orientation * current_state.speed)
            + (fd + f_rep).guarded_division(current_state.mass)? * step.dt;
        // The side lines run along the widest the ellipse gets, plus the interpolation margin.
        for wall in step.walls_ahead(
            velocity_without_walls.normalized() * WALL_SEARCH_RADIUS,
            current_state.b_max + self.max_geometry_interpolation_distance,
        )? {
            repwall += self.force_rep_wall(current_state, &wall);
        }
        let acc = (fd + f_rep + repwall).guarded_division(current_state.mass)?;

        let velocity = (current_state.orientation * current_state.speed) + acc * step.dt;

        let next_state = next.generalized_centrifugal_force_mut()?;
        // An agent that has practically arrived forgets its desired direction.
        next_state.e0 = e0.unwrap_or_default();
        next_state.orientation_delay = next_state.orientation_delay.wrapping_add(1);
        next_state.orientation = velocity.normalized();
        next_state.speed = velocity.norm();
        Ok(velocity * step.dt)
    }

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()> {
        let state = agent.state.generalized_centrifugal_force()?;

        if !state.orientation.is_unit_length() {
            return Err(Error::InvalidValue(format!(
                "Orientation is invalid: {}. Length should be 1.",
                state.orientation
            )));
        }
        for (value, min, max, name) in [
            (state.mass, 1.0, 100.0, "mass"),
            (state.tau, 0.1, 10.0, "tau"),
            (state.v0, 0.0, 10.0, "v0"),
            (state.av, 0.0, 10.0, "Av"),
            (state.a_min, 0.1, 1.0, "AMin"),
            (state.b_min, 0.1, 1.0, "BMin"),
            (state.b_max, state.b_min, 2.0, "BMax"),
        ] {
            validate_constraint(value, min, max, name, false)?;
        }

        let here = agent.location.xy();
        for neighbor in view.other_agents_in_range(2.0)? {
            let contact_dist = Self::agent_to_agent_spacing(state, &neighbor)?;
            let distance = neighbor.relative_position.norm();
            if contact_dist >= distance {
                return Err(Error::InvalidValue(format!(
                    "Model constraint violation: Agent at {here} too close to agent at {}: \
                     distance {}, contactDist {}, effective distance {}",
                    here + neighbor.relative_position,
                    FmtDouble(distance),
                    FmtDouble(contact_dist),
                    FmtDouble(distance - contact_dist),
                )));
            }
        }

        let max_radius = max(state.a_min, state.b_max) / 2.0;
        if view.walls_in_range(max_radius)?.next().is_some() {
            return Err(Error::InvalidValue(format!(
                "Model constraint violation: Agent {here} too close to geometry boundaries, \
                 distance < {}",
                FmtDouble(max_radius),
            )));
        }
        Ok(())
    }
}
