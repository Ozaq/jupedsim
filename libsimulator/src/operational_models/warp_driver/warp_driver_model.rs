// SPDX-License-Identifier: LGPL-3.0-or-later
//! WarpDriver collision-avoidance model.
//! Based on Wolinski, Lin, and Pettré (2016) — PhD thesis Chapter 4, Appendix B.
//!
//! Warp operators implemented (B.1–B.15):
//! - `W_ref`: local frame change (`W_local`: A's frame → B's frame)
//! - `W_th`: time horizon normalization (B.1–B.3)
//! - `W_tu`: time uncertainty with probability scaling (B.4–B.6)
//! - `W_r`: radius normalization via Minkowski sum (B.7–B.9)
//! - `W_v`: velocity shear (B.10–B.12)
//! - `W_vu`: anisotropic velocity uncertainty with probability scaling (B.13–B.15)
//!
//! Non-thesis safety mechanisms (practical additions):
//! - Short-range repulsion (3× combined radius) to prevent overlaps
//! - Boundary wall steering
//! - Stuck detection with lateral detour to break narrow-passage deadlocks
//! - Lateral perturbation for symmetry breaking
//!
//! TODO: `W_ref` currently uses simple `W_local` (straight-line frame change).
//!   The thesis defines graph-based variants (Algorithm 3) that warp space
//!   along navigable paths — `W_el` (environment layout), `W_io` (obstacle
//!   interactions), `W_ob` (observed behaviors). These would enable anticipatory
//!   avoidance around corners and bends. The routing infrastructure exists
//!   (`RoutingEngine` provides the full waypoint path);
//!   the path could serve as the graph for Algorithm 3's spatial projection.

use super::WarpDriverModelState as State;
use crate::{
    agent_view::{AgentStep, AgentView, NeighborView},
    error::{Error, Result, vec_with_room},
    fmt::FmtDouble,
    generic_agent::GenericAgent,
    kernel::Vector,
    mathematics::{clamp, max, min},
    operational_models::{
        OperationalModel, OperationalModelState, OperationalModelType,
        agent_rng::{AgentRngSeeder, seeded_stream},
        operational_model::validate_limited_overlap,
    },
};

/// The parameters of a [`WarpDriverModel`]. `sigma` has no meaningful default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WarpDriverParameters {
    pub sigma: f64,
    pub time_horizon: f64,
    pub step_size: f64,
    pub time_uncertainty: f64,
    pub velocity_uncertainty_x: f64,
    pub velocity_uncertainty_y: f64,
    pub num_samples: i32,
    pub rng_seed: u64,
}

impl WarpDriverParameters {
    /// All others as they are by default.
    pub fn with_sigma(sigma: f64) -> Self {
        Self {
            sigma,
            time_horizon: 2.0,
            step_size: 0.5,
            time_uncertainty: 0.5,
            velocity_uncertainty_x: 0.2,
            velocity_uncertainty_y: 0.2,
            num_samples: 20,
            rng_seed: 42,
        }
    }
}

// ============================================================================
// IntrinsicField
// ============================================================================

/// Precomputed 2D collision probability field I(x,y) and its gradient.
/// Constant along time axis; time is a validity window [0,1] normalized.
///
/// Covers [-3, 3] x [-3, 3], `SIZE` by `SIZE` grid points, y running fastest.
#[derive(Clone, Debug)]
struct IntrinsicField {
    values: Vec<f64>,
    /// (dI/dx, dI/dy)
    gradients: Vec<Vector>,
}

impl IntrinsicField {
    const MIN: f64 = -3.0;
    const MAX: f64 = 3.0;
    /// Distance of two grid points.
    const SPACING: f64 = 0.1;
    const SIZE: usize = 61;

    fn new(sigma: f64) -> Self {
        // For each grid point, numerically integrate the convolution over the disk.
        const INTEGRATION_STEP: f64 = 0.05;
        const INTEGRATION_RADIUS: f64 = 1.0; // unit disk support

        let size = Self::SIZE;
        let sigma_squared = sigma * sigma;

        // Compute I(x,y) = (f * g)(x,y) where g = unit disk, f = Gaussian(sigma).
        let mut values = Vec::with_capacity(size * size);
        for ix in 0..size {
            for iy in 0..size {
                let px = Self::MIN + ix as f64 * Self::SPACING;
                let py = Self::MIN + iy as f64 * Self::SPACING;

                let mut val = 0.0;
                // Integrate f(px-u, py-v) * g(u,v) du dv over g's support (unit disk)
                let mut u = -INTEGRATION_RADIUS;
                while u <= INTEGRATION_RADIUS {
                    let mut v = -INTEGRATION_RADIUS;
                    while v <= INTEGRATION_RADIUS {
                        if u * u + v * v <= 1.0 {
                            let dx2 = px - u;
                            let dy2 = py - v;
                            val += (-(dx2 * dx2 + dy2 * dy2) / (2.0 * sigma_squared)).exp();
                        }
                        v += INTEGRATION_STEP;
                    }
                    u += INTEGRATION_STEP;
                }
                val *= INTEGRATION_STEP * INTEGRATION_STEP;
                values.push(val);
            }
        }

        // Normalize so peak ≈ 1
        let max_val = values.iter().copied().reduce(max).unwrap_or_default();
        if max_val > 0.0 {
            for v in &mut values {
                *v /= max_val;
            }
        }

        // Compute gradients via central differences
        let mut gradients = Vec::with_capacity(size * size);
        for ix in 0..size {
            for iy in 0..size {
                let mut d_idx = 0.0;
                let mut d_idy = 0.0;
                if ix > 0 && ix < size - 1 {
                    d_idx = (values[(ix + 1) * size + iy] - values[(ix - 1) * size + iy])
                        / (2.0 * Self::SPACING);
                }
                if iy > 0 && iy < size - 1 {
                    d_idy = (values[ix * size + (iy + 1)] - values[ix * size + (iy - 1)])
                        / (2.0 * Self::SPACING);
                }
                gradients.push(Vector::new(d_idx, d_idy));
            }
        }
        Self { values, gradients }
    }

    /// Bilinear interpolation. Returns (0, (0, 0)) for out-of-bounds.
    fn sample(&self, x: f64, y: f64) -> (f64, Vector) {
        if x < Self::MIN || x > Self::MAX || y < Self::MIN || y > Self::MAX {
            return (0.0, Vector::ZERO);
        }

        let fx = (x - Self::MIN) / Self::SPACING;
        let fy = (y - Self::MIN) / Self::SPACING;
        // Rounds towards zero, NaN becomes 0.
        let ix = clamp(fx as i32, 0, Self::SIZE as i32 - 2);
        let iy = clamp(fy as i32, 0, Self::SIZE as i32 - 2);
        let sx = fx - f64::from(ix);
        let sy = fy - f64::from(iy);

        // Indices of the corners of the cell, named by the steps in x and y.
        let i00 = ix as usize * Self::SIZE + iy as usize;
        let i10 = i00 + Self::SIZE;
        let i01 = i00 + 1;
        let i11 = i10 + 1;

        // Bilinear interpolation
        let v = &self.values;
        let val = v[i00] * (1.0 - sx) * (1.0 - sy)
            + v[i10] * sx * (1.0 - sy)
            + v[i01] * (1.0 - sx) * sy
            + v[i11] * sx * sy;

        let g = &self.gradients;
        let grad = g[i00] * ((1.0 - sx) * (1.0 - sy))
            + g[i10] * (sx * (1.0 - sy))
            + g[i01] * ((1.0 - sx) * sy)
            + g[i11] * (sx * sy);

        (val, grad)
    }
}

// ============================================================================
// Warp Operators
// ============================================================================

/// 3-component space-time point/vector used internally
#[derive(Clone, Copy, Debug, Default)]
struct SpaceTimePoint {
    x: f64,
    y: f64,
    t: f64,
}

/// `W_local`: change of reference frame from agent a to agent b. Everything is expressed
/// relative to a, so a sits at the origin and b at `rel_pos_b`.
fn warp_local_forward(
    s: SpaceTimePoint,
    rel_pos_b: Vector,
    orient_a: Vector,
    orient_b: Vector,
) -> SpaceTimePoint {
    // Rotate from a's frame to the axis aligned frame around a
    let cos_a = orient_a.x;
    let sin_a = orient_a.y;
    let wx = cos_a * s.x - sin_a * s.y;
    let wy = sin_a * s.x + cos_a * s.y;

    // ... and on into b's frame
    let dx = wx - rel_pos_b.x;
    let dy = wy - rel_pos_b.y;
    let cos_b = orient_b.x;
    let sin_b = orient_b.y;
    SpaceTimePoint {
        x: cos_b * dx + sin_b * dy,
        y: -sin_b * dx + cos_b * dy,
        t: s.t,
    }
}

/// `W_v`: velocity shear. In b's frame, x' = x - `speed_b` * t
fn warp_velocity_forward(s: SpaceTimePoint, speed_b: f64) -> SpaceTimePoint {
    SpaceTimePoint {
        x: s.x - speed_b * s.t,
        ..s
    }
}

/// `W_r`: radius scaling (B.7). `W_r(s)` = s ★ (1/α, 1/α, 1).
fn warp_radius_forward(s: SpaceTimePoint, radius_b: f64) -> SpaceTimePoint {
    let inv_r = 1.0 / max(radius_b, 1e-6);
    SpaceTimePoint {
        x: s.x * inv_r,
        y: s.y * inv_r,
        t: s.t,
    }
}

/// `W_ts`: time uncertainty. Scale (x,y) by 1/(1 + lambda*t)
fn warp_time_uncertainty_forward(s: SpaceTimePoint, lambda: f64) -> SpaceTimePoint {
    let scale = 1.0 / (1.0 + lambda * max(s.t, 0.0));
    SpaceTimePoint {
        x: s.x * scale,
        y: s.y * scale,
        t: s.t,
    }
}

/// B.13: β₁ = 1/(1 + α₁·v/v_pref), β₂ = 1 + α₂·v/v_pref.
/// Since we use v0 for both current and preferred speed, v/v_pref = 1.
fn velocity_uncertainty_factors(uncertainty_x: f64, uncertainty_y: f64) -> (f64, f64) {
    (1.0 / (1.0 + uncertainty_x), 1.0 + uncertainty_y)
}

/// `W_vu`: velocity uncertainty (B.13). Anisotropic scaling:
/// β₁ = 1/(1 + α₁) compresses x, β₂ = 1 + α₂ expands y.
fn warp_velocity_uncertainty_forward(
    s: SpaceTimePoint,
    uncertainty_x: f64,
    uncertainty_y: f64,
) -> SpaceTimePoint {
    let (beta1, beta2) = velocity_uncertainty_factors(uncertainty_x, uncertainty_y);
    SpaceTimePoint {
        x: s.x * beta1,
        y: s.y * beta2,
        t: s.t,
    }
}

/// Full composition: forward from a's frame to b's Intrinsic Field space
/// Order: `W_local` -> `W_v` -> `W_r` -> `W_ts` -> `W_vu`
/// Then check `W_th` (time validity)
struct WarpParams {
    rel_pos_b: Vector,
    orient_a: Vector,
    orient_b: Vector,
    speed_b: f64,
    radius_b: f64,
    lambda: f64,
    velocity_uncertainty_x: f64,
    velocity_uncertainty_y: f64,
    time_horizon: f64,
}

impl WarpParams {
    /// Probability scaling (B.5 + B.14): product of inverse probability transforms.
    /// W_tu^{-1}(p) = p*beta^2, W_vu^{-1}(p) = p*beta1*beta2.
    fn probability_scale(&self, s_original: SpaceTimePoint) -> f64 {
        let beta_tu = 1.0 / (1.0 + self.lambda * max(s_original.t, 0.0));
        let (beta1, beta2) =
            velocity_uncertainty_factors(self.velocity_uncertainty_x, self.velocity_uncertainty_y);
        beta_tu * beta_tu * beta1 * beta2
    }

    /// The first three warps, up to the coordinates `W_ts` starts from.
    fn forward_to_time_uncertainty(&self, s: SpaceTimePoint) -> SpaceTimePoint {
        let s = warp_local_forward(s, self.rel_pos_b, self.orient_a, self.orient_b);
        let s = warp_velocity_forward(s, self.speed_b);
        warp_radius_forward(s, self.radius_b)
    }

    fn compose_forward(&self, s: SpaceTimePoint) -> SpaceTimePoint {
        let s = self.forward_to_time_uncertainty(s);
        let s = warp_time_uncertainty_forward(s, self.lambda);
        let s = warp_velocity_uncertainty_forward(
            s,
            self.velocity_uncertainty_x,
            self.velocity_uncertainty_y,
        );
        // Normalize time: map [0, time_horizon] -> [0, 1]
        SpaceTimePoint {
            t: if self.time_horizon > 0.0 {
                s.t / self.time_horizon
            } else {
                0.0
            },
            ..s
        }
    }

    /// Gradient transform: takes 2D gradient from [`IntrinsicField`], returns 3D space-time
    /// gradient in a's frame. Applies inverse Jacobians in reverse order.
    fn compose_gradient_inverse(
        &self,
        grad_i: Vector,
        s_original: SpaceTimePoint,
    ) -> SpaceTimePoint {
        // Start with 3-component gradient in Intrinsic Field space: (grad_i.x, grad_i.y, 0)
        // since dI/dt = 0
        let mut gx = grad_i.x;
        let mut gy = grad_i.y;
        let mut gt = 0.0;

        // Time normalization inverse Jacobian: dt_original = dt_normalized * time_horizon
        // So dI/dt_original = dI/dt_normalized / time_horizon
        // But dI/dt = 0, so gt stays 0 at this point. However, the spatial components
        // pick up time contributions from the velocity shear.

        // W_vu^-1: anisotropic scaling (B.15). Inverse scales gradient by the
        // forward factors (beta1, beta2) since J_vu = diag(beta1, beta2, 1).
        let (beta1, beta2) =
            velocity_uncertainty_factors(self.velocity_uncertainty_x, self.velocity_uncertainty_y);
        gx *= beta1;
        gy *= beta2;

        // W_tu^-1 (B.6): spatial gradient scaled by beta, temporal gets cross-terms.
        // Coordinates at W_tu input = after W_ref -> W_v -> W_r on s_original.
        // TODO(perf): compose_forward already computes this intermediate; cache and
        // reuse instead of recomputing the three warps here. ~15% per-sample saving.
        let beta = 1.0 / (1.0 + self.lambda * max(s_original.t, 0.0));
        let s_at_tu = self.forward_to_time_uncertainty(s_original);
        let gamma1 = -self.lambda * beta * beta * s_at_tu.x;
        let gamma2 = -self.lambda * beta * beta * s_at_tu.y;
        let gx_old = gx;
        let gy_old = gy;
        gx *= beta;
        gy *= beta;
        gt += gamma1 * gx_old + gamma2 * gy_old;

        // W_r^-1: identity (B.9).

        // W_v^-1 (B.12): g + (0, 0, -v·g.x).
        gt -= self.speed_b * gx;

        // W_local inverse Jacobian: rotate from b's frame back to a's frame
        let cos_a = self.orient_a.x;
        let sin_a = self.orient_a.y;
        let cos_b = self.orient_b.x;
        let sin_b = self.orient_b.y;

        // Combined rotation: b's frame -> world -> a's frame
        // R_a^T * R_b applied to gradient
        let cos_ab = cos_a * cos_b + sin_a * sin_b;
        let sin_ab = sin_a * cos_b - cos_a * sin_b;
        SpaceTimePoint {
            x: cos_ab * gx + sin_ab * gy,
            y: -sin_ab * gx + cos_ab * gy,
            t: gt,
        }
    }
}

// ============================================================================
// WarpDriverModel
// ============================================================================

/// A point of the projected trajectory with the combined probability of a collision there and its
/// gradient.
#[derive(Clone, Copy, Debug)]
struct Sample {
    /// trajectory point in agent-centric space-time
    r: SpaceTimePoint,
    p_total: f64,
    grad_total: SpaceTimePoint,
}

#[derive(Clone, Debug)]
pub struct WarpDriverModel {
    parameters: WarpDriverParameters,
    cut_off_radius: f64,
    intrinsic_field: IntrinsicField,
    /// Hands out the agents' random number streams.
    rng_seeder: AgentRngSeeder,
}

/// The direction of `orientation`, +x if it has none.
fn direction_or_default(orientation: Vector) -> Vector {
    if orientation.norm() < 1e-9 {
        Vector::new(1.0, 0.0)
    } else {
        orientation.normalized()
    }
}

impl WarpDriverModel {
    /// Fails unless `sigma` is positive. The other parameters are checked with every new agent.
    pub fn new(parameters: WarpDriverParameters) -> Result<Self> {
        if parameters.sigma <= 0.0 {
            return Err(Error::InvalidValue(format!(
                "WarpDriverModel: sigma must be > 0, got {}",
                FmtDouble(parameters.sigma)
            )));
        }
        Ok(Self {
            // Neighborhood cutoff: maximum distance at which a neighbor can still
            // collide with us within time_horizon. Two agents closing head-on cover
            // 2 * v_max * time_horizon, plus their combined radii, plus a small margin.
            // v_max and r_max are hardcoded pedestrian defaults.
            cut_off_radius: 2.0 * 1.5 * parameters.time_horizon + 2.0 * 0.3 + 0.5,
            intrinsic_field: IntrinsicField::new(parameters.sigma),
            rng_seeder: AgentRngSeeder::new(parameters.rng_seed),
            parameters,
        })
    }

    /// Short-range repulsion: not part of the original Wolinski et al. (2016)
    /// model, which is purely anticipatory. Added as a practical safety net
    /// because the collision probability field alone cannot guarantee separation
    /// when agents are already close (dense crowds, late reactions).
    /// Similar to the pushout mechanisms in CFS and AVM.
    fn repulsion(
        current_state: &State,
        desired_dir: Vector,
        neighbors: &[NeighborView<'_>],
    ) -> Vector {
        let speed = current_state.v0;
        let mut repulsion = Vector::ZERO;
        for neighbor in neighbors {
            let Ok(neighbor_state) = neighbor.state.warp_driver() else {
                continue;
            };
            let diff = neighbor.relative_position * -1.0;
            let dist = diff.norm();
            let combined_radius = current_state.radius + neighbor_state.radius;
            if dist < combined_radius * 3.0 && dist > 1e-6 {
                let overlap = combined_radius * 3.0 - dist;
                repulsion += diff.normalized() * (speed * overlap / dist);
            } else if dist <= 1e-6 {
                repulsion += Vector::new(-desired_dir.y, desired_dir.x) * speed;
            }
        }
        repulsion
    }

    /// Perceive: adds the collision probabilities with the neighbors to the `samples`.
    fn perceive(
        &self,
        current_state: &State,
        effective_orient: Vector,
        neighbors: &[NeighborView<'_>],
        samples: &mut [Sample],
    ) {
        for neighbor in neighbors {
            let Ok(neighbor_state) = neighbor.state.warp_driver() else {
                continue;
            };

            // TODO(perf): WarpParams and all neighbor-derived constants (orientation,
            // speed, Minkowski radius, rotation matrix cos_ab/sin_ab used in the
            // gradient inverse) are loop-invariant w.r.t. the sample index. Hoist
            // them out of the sample loop and precompute once per (ped, neighbor).
            let wp = WarpParams {
                rel_pos_b: neighbor.relative_position,
                orient_a: effective_orient,
                orient_b: direction_or_default(neighbor_state.orientation),
                speed_b: neighbor_state.v0,
                radius_b: current_state.radius + neighbor_state.radius, // Minkowski sum
                lambda: self.parameters.time_uncertainty,
                velocity_uncertainty_x: self.parameters.velocity_uncertainty_x,
                velocity_uncertainty_y: self.parameters.velocity_uncertainty_y,
                time_horizon: self.parameters.time_horizon,
            };

            for s in &mut *samples {
                // Forward warp sample point to neighbor's Intrinsic Field space
                let warped = wp.compose_forward(s.r);

                // Time validity check: must be in [0, 1] (normalized)
                if warped.t < 0.0 || warped.t > 1.0 {
                    continue;
                }

                // Lookup Intrinsic Field (2D) and apply probability scaling (B.5, B.14)
                let (intrinsic_p, grad_i) = self.intrinsic_field.sample(warped.x, warped.y);
                let p_b = intrinsic_p * wp.probability_scale(s.r);

                if p_b < 1e-12 {
                    continue;
                }

                // Transform gradient back to agent's frame
                let grad_b = wp.compose_gradient_inverse(grad_i, s.r);

                // Union formula: p_new = p + p_b - p * p_b
                let p_old = s.p_total;
                s.p_total = p_old + p_b - p_old * p_b;
                let grad = &mut s.grad_total;
                grad.x = grad.x + grad_b.x - p_old * grad_b.x - p_b * grad.x;
                grad.y = grad.y + grad_b.y - p_old * grad_b.y - p_b * grad.y;
                grad.t = grad.t + grad_b.t - p_old * grad_b.t - p_b * grad.t;
            }
        }
    }

    /// Solve: gradient descent on the trajectory. Returns the new velocity in the agent's frame.
    fn solve(&self, speed: f64, dt_sample: f64, samples: &[Sample]) -> Vector {
        // Integrate N, P, G, S per Eq. 4-7
        let mut n = 0.0;
        let mut p = 0.0;
        let mut g = SpaceTimePoint::default();
        let mut s = SpaceTimePoint::default();

        for sample in samples {
            n += sample.p_total * dt_sample;
            p += sample.p_total * sample.p_total * dt_sample;
            g.x += sample.p_total * sample.grad_total.x * dt_sample;
            g.y += sample.p_total * sample.grad_total.y * dt_sample;
            g.t += sample.p_total * sample.grad_total.t * dt_sample;
            s.x += sample.p_total * sample.r.x * dt_sample;
            s.y += sample.p_total * sample.r.y * dt_sample;
            s.t += sample.p_total * sample.r.t * dt_sample;
        }

        if n < 1e-9 {
            // No collision risk — follow projected trajectory
            return Vector::new(speed, 0.0);
        }
        p /= n;
        g.x /= n;
        g.y /= n;
        g.t /= n;
        s.x /= n;
        s.y /= n;
        s.t /= n;

        // q = S - alpha * P * G  (Eq. 8)
        let step_size = self.parameters.step_size;
        let q = SpaceTimePoint {
            x: s.x - step_size * p * g.x,
            y: s.y - step_size * p * g.y,
            t: s.t - step_size * p * g.t,
        };

        if q.t > 1e-9 {
            Vector::new(q.x / q.t, q.y / q.t)
        } else {
            Vector::new(speed, 0.0)
        }
    }

    /// Detour mode: the agent is currently on a lateral detour to break a deadlock.
    fn continue_detour(
        current_state: &State,
        next_state: &mut State,
        desired_dir: Vector,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let v0 = current_state.v0;
        let direction_towards = |side: i32| {
            let side = f64::from(side);
            let lateral = Vector::new(-desired_dir.y * side, desired_dir.x * side);
            (lateral * 0.8 + desired_dir * 0.2).normalized()
        };
        let movement_along = |detour_dir: Vector| detour_dir * v0 * 0.5 * step.dt;

        let mut stuck_time = current_state.stuck_time;
        let mut displacement =
            Vector::new(current_state.displacement_x, current_state.displacement_y);
        let mut detour_time = current_state.detour_time;
        let mut detour_side = current_state.detour_side;

        detour_time -= step.dt;
        let mut detour_dir = direction_towards(detour_side);
        let mut movement = movement_along(detour_dir);
        // If detour would leave the walkable area, try the other side
        if !step.no_geometry_along(movement)? {
            detour_side = detour_side.wrapping_neg();
            detour_dir = direction_towards(detour_side);
            movement = movement_along(detour_dir);
            // If both sides fail, just creep toward goal
            if !step.no_geometry_along(movement)? {
                movement = desired_dir * v0 * 0.1 * step.dt;
                detour_dir = desired_dir;
            }
        }
        displacement += movement;
        if detour_time <= 0.0 {
            detour_time = 0.0;
            stuck_time = 0.0;
            // FIXME: this drops the displacement *including* this step's movement, while the
            // progress reset in compute_next_state drops it *excluding* it. The two resets
            // therefore disagree by one step, so the progress window starts later after a detour
            // than after normal progress. Kept as it was to keep the behaviour unchanged.
            displacement = Vector::ZERO;
        }
        next_state.orientation = detour_dir;
        next_state.stuck_time = stuck_time;
        next_state.displacement_x = displacement.x;
        next_state.displacement_y = displacement.y;
        next_state.detour_time = detour_time;
        next_state.detour_side = detour_side;
        Ok(movement)
    }

    /// Progress and stuck detection, and the smoothing of `new_vel_world`, while the agent is on
    /// no detour.
    fn walk_on(
        current_state: &State,
        next_state: &mut State,
        orient: Vector,
        new_vel_world: Vector,
        dt: f64,
    ) -> Result<Vector> {
        const STUCK_THRESHOLD: f64 = 5.0; // seconds before triggering detour
        const DETOUR_DURATION: f64 = 1.0; // seconds of lateral movement
        const PROGRESS_RADIUS: f64 = 0.3; // must move this far to count as progress
        const SMOOTHING: f64 = 0.5; // weight of new velocity (1.0 = no smoothing)

        let v0 = current_state.v0;
        let mut displacement =
            Vector::new(current_state.displacement_x, current_state.displacement_y);
        let mut detour_time = current_state.detour_time;
        let mut detour_side = current_state.detour_side;

        // Measure the accumulated displacement over the stuck window
        let mut stuck_time = current_state.stuck_time + dt;
        let net_displacement = displacement.norm();

        if net_displacement > PROGRESS_RADIUS {
            // Real progress — start measuring again from where the agent stands now
            stuck_time = 0.0;
            displacement = Vector::ZERO;
        } else if stuck_time >= STUCK_THRESHOLD {
            // Stuck: no net progress for STUCK_THRESHOLD seconds — enter detour
            let rng = seeded_stream(&mut next_state.rng, OperationalModelType::WarpDriver)?;
            detour_side = rng.uniform_int(0, 1) * 2 - 1; // -1 or +1
            detour_time = DETOUR_DURATION;
            stuck_time = 0.0;
        }

        // Velocity smoothing: blend new velocity with previous orientation to damp
        // oscillations in dense clusters where agents flip direction every frame.
        let mut smoothed_vel =
            new_vel_world * SMOOTHING + orient * (new_vel_world.norm() * (1.0 - SMOOTHING));
        let smoothed_speed = smoothed_vel.norm();
        if smoothed_speed > v0 && smoothed_speed > 1e-9 {
            smoothed_vel = smoothed_vel * (v0 / smoothed_speed);
        }

        let movement = smoothed_vel * dt;

        next_state.orientation = if smoothed_vel.norm() > 1e-9 {
            smoothed_vel.normalized()
        } else {
            orient
        };
        next_state.stuck_time = stuck_time;
        next_state.displacement_x = displacement.x + movement.x;
        next_state.displacement_y = displacement.y + movement.y;
        next_state.detour_time = detour_time;
        next_state.detour_side = detour_side;
        Ok(movement)
    }
}

impl OperationalModel for WarpDriverModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::WarpDriver
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let current_state = current.warp_driver()?;
        let next_state = next.warp_driver_mut()?;
        let rng = seeded_stream(&mut next_state.rng, self.model_type())?;
        let speed = current_state.v0;

        // State orientation (unit vector). If zero, default to +x.
        let orient = direction_or_default(current_state.orientation);

        let desired_dir = step.route_orientation();
        if desired_dir == Vector::ZERO {
            // The old update carried default-initialized stuck/detour state here,
            // so applying it reset that state; replicate that reset.
            // [RL, FIXME] This is expected to be dead code and should be removed in a subsequent
            //             cleanup.
            next_state.orientation = orient;
            next_state.stuck_time = 0.0;
            next_state.displacement_x = 0.0;
            next_state.displacement_y = 0.0;
            next_state.detour_time = 0.0;
            next_state.detour_side = 1;
            return Ok(Vector::ZERO);
        }

        // Use desired direction as agent's effective orientation for the frame
        let effective_orient = desired_dir;

        // === Step 1: Projected trajectory in agent-centric space ===
        // r(t) = (speed * t, 0, t) for t in [0, time_horizon]
        let num_samples = self.parameters.num_samples;
        let dt_sample =
            self.parameters.time_horizon / f64::from(max(num_samples.wrapping_sub(1), 1));

        // === Step 2: Perceive - build collision probability field ===
        let neighbors =
            step.other_agents_in_range_if(self.cut_off_radius, |n| step.no_geometry_between(n))?;
        let repulsion = Self::repulsion(current_state, desired_dir, &neighbors);

        if num_samples < 0 {
            // No agent with such a model passes the constraint check, but a custom model may
            // delegate to it without one.
            return Err(Error::InvalidValue(format!(
                "WarpDriverModel: numSamples must not be negative, got {num_samples}"
            )));
        }

        // Random perturbation: small lateral offset on trajectory samples to break
        // symmetry in perfectly aligned head-on encounters where the gradient field
        // cancels by symmetry, producing no lateral avoidance.
        let mut samples: Vec<Sample> = vec_with_room(num_samples as usize, "samples")?;
        samples.extend((0..num_samples).map(|i| {
            let t = f64::from(i) * dt_sample;
            let lateral_perturbation = rng.uniform_real(-0.05, 0.05);
            Sample {
                r: SpaceTimePoint {
                    x: speed * t,
                    y: lateral_perturbation,
                    t,
                },
                p_total: 0.0,
                grad_total: SpaceTimePoint::default(),
            }
        }));
        self.perceive(current_state, effective_orient, &neighbors, &mut samples);

        // === Step 3: Solve - gradient descent on trajectory ===
        let new_vel_local = self.solve(speed, dt_sample, &samples);
        let new_speed = min(new_vel_local.norm(), current_state.v0);

        // Convert to world coordinates: rotate by effective_orient
        let mut new_vel_world = if new_speed > 1e-9 {
            new_vel_local
                .normalized()
                .rotate(effective_orient.x, effective_orient.y)
                * new_speed
        } else {
            desired_dir * current_state.v0 * 0.01 // tiny push towards goal
        };

        new_vel_world += repulsion;

        // Boundary avoidance: steer agents away from walls
        let reach = current_state.radius * 3.0;
        for wall in step.walls_ahead(new_vel_world.normalized() * reach, reach)? {
            if wall.distance > 1e-6 && wall.distance < reach {
                let steering = current_state.v0 * (reach - wall.distance) / wall.distance;
                new_vel_world += wall.normal * steering;
            }
        }

        // Re-clamp speed to v0 after wall steering
        let final_speed = new_vel_world.norm();
        if final_speed > current_state.v0 && final_speed > 1e-9 {
            new_vel_world = new_vel_world * (current_state.v0 / final_speed);
        }

        // Stuck detection: accumulate the movement since the last reset over a time window.
        // Catches oscillating agents that periodically spike above the speed threshold but make
        // no real progress.
        if current_state.detour_time > 0.0 {
            Self::continue_detour(current_state, next_state, desired_dir, step)
        } else {
            Self::walk_on(current_state, next_state, orient, new_vel_world, step.dt)
        }
    }

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()> {
        let id = agent.id;
        let Ok(state) = agent.state.warp_driver() else {
            return Err(Error::InvalidType(format!(
                "WarpDriverModel constraint check: agent {id} does not have WarpDriverModel data"
            )));
        };
        let invalid = |what: &str| {
            Err(Error::InvalidValue(format!(
                "WarpDriverModel constraint check: agent {id} has invalid {what}"
            )))
        };
        let parameters = &self.parameters;
        // None of the comparisons is true for NaN.
        if state.radius <= 0.0 {
            return invalid(&format!("radius {}", FmtDouble(state.radius)));
        }
        if state.v0 < 0.0 {
            return invalid(&format!("v0 {}", FmtDouble(state.v0)));
        }
        if parameters.time_horizon <= 0.0 {
            let value = FmtDouble(parameters.time_horizon);
            return invalid(&format!("timeHorizon {value}, must be > 0"));
        }
        if parameters.step_size <= 0.0 {
            let value = FmtDouble(parameters.step_size);
            return invalid(&format!("stepSize {value}, must be > 0"));
        }
        if parameters.num_samples < 1 {
            let value = parameters.num_samples;
            return invalid(&format!("numSamples {value}, must be >= 1"));
        }
        for (value, name) in [
            (parameters.time_uncertainty, "timeUncertainty"),
            (parameters.velocity_uncertainty_x, "velocityUncertaintyX"),
            (parameters.velocity_uncertainty_y, "velocityUncertaintyY"),
        ] {
            if value < 0.0 {
                return invalid(&format!("{name} {}, must be >= 0", FmtDouble(value)));
            }
        }
        validate_limited_overlap(agent, view, state.radius)
    }

    fn seed_agent_state(&mut self, state: &mut OperationalModelState) -> Result<()> {
        state.warp_driver_mut()?.rng = Some(self.rng_seeder.next_stream());
        Ok(())
    }
}
