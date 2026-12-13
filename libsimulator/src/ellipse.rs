// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{
    kernel::{Point, Vector},
    mathematics::J_EPS,
};

/// The shape of an agent in the generalized centrifugal force model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse {
    pub av: f64,
    pub amin: f64,
    pub bmax: f64,
    pub bmin: f64,
}

impl Default for Ellipse {
    fn default() -> Self {
        Self {
            av: 0.53,
            amin: 0.18,
            bmax: 0.25,
            bmin: 0.20,
        }
    }
}

impl Ellipse {
    /// Calculates the semi-major axis (EA) of an ellipse based on the given speed.
    ///
    /// The ellipse adapts dynamically depending on the agent's speed. This method computes
    /// the semi-axis length in the direction of movement, reflecting how the ellipse
    /// elongates as speed increases.
    ///
    /// `speed` is the current speed of the object (must be non-negative). Returns the computed
    /// semi-axis length in the velocity direction.
    pub fn get_ea(&self, speed: f64) -> f64 {
        self.amin + speed * self.av
    }

    /// Calculates the semi-minor axis (EB) of an ellipse orthogonal to the direction of velocity.
    ///
    /// This method computes the ellipse's semi-axis length perpendicular to the object's movement,
    /// allowing the ellipse to contract or expand based on the provided scaling factor.
    ///
    /// `scale` is a scaling factor typically in the range [0, 1]: 0 gives `bmax`, 1 gives `bmin`.
    /// Returns the computed semi-axis length orthogonal to the velocity direction.
    ///
    /// Values of `scale` outside the [0, 1] range may produce unexpected results. No input
    /// validation is performed on it.
    pub fn get_eb(&self, scale: f64) -> f64 {
        let delta_b = self.bmax - self.bmin;
        self.bmax - delta_b * scale
    }

    /// Calculates the effective distance between two ellipses.
    ///
    /// This function computes the shortest distance between two ellipses. It does so by:
    ///
    /// 1. **Coordinate Transformation:**
    ///    Transforms the center of each ellipse into the local coordinate system of the other
    ///    using their orientation vectors.
    ///
    /// 2. **Closest Point Determination:**
    ///    Identifies the closest point on each ellipse to the other ellipse in their respective
    ///    coordinate systems.
    ///
    /// 3. **Effective Distance Calculation:**
    ///    Calculates the Euclidean distance between these two closest points on the ellipses.
    pub fn effective_distance_to_ellipse(
        &self,
        e2: &Self,
        center_first: Point,
        center_second: Point,
        scale_first: f64,
        scale_second: f64,
        speed_first: f64,
        speed_second: f64,
        orientation_first: Vector,
        orientation_second: Vector,
    ) -> f64 {
        let e2in_e1 = center_second.transform_to_ellipse_coordinates(
            center_first,
            orientation_first.x,
            orientation_first.y,
        );
        let e1in_e2 = center_first.transform_to_ellipse_coordinates(
            center_second,
            orientation_second.x,
            orientation_second.y,
        );

        let r1 = self.point_on_ellipse(
            e2in_e1,
            scale_first,
            center_first,
            speed_first,
            orientation_first,
        );
        let r2 = e2.point_on_ellipse(
            e1in_e2,
            scale_second,
            center_second,
            speed_second,
            orientation_second,
        );

        (r1 - r2).norm()
    }

    /// Computes the point on the ellipse boundary along the line from the ellipse center to point
    /// P.
    ///
    /// Given a point P in the local coordinate system of the ellipse, this function finds the
    /// corresponding point on the ellipse that lies on the same line extending from the center
    /// through P.
    ///
    /// **Behavior:**
    /// - If P is very close to the ellipse center, it defaults to returning the point (a, 0) on the
    ///   ellipse.
    /// - Otherwise, it scales the direction from the center to P by the ellipse's semi-major and
    ///   semi-minor axes.
    ///
    /// Returns the point on the ellipse boundary, transformed into the global coordinate system.
    pub fn point_on_ellipse(
        &self,
        p: Vector,
        scale: f64,
        center: Point,
        speed: f64,
        orientation: Vector,
    ) -> Point {
        let r = p.x * p.x + p.y * p.y;

        // Handle degenerate case when P is very close to the ellipse center
        if r < J_EPS * J_EPS {
            let cp = Vector::new(self.get_ea(speed), 0.0);
            return cp.transform_to_cartesian_coordinates(center, orientation.x, orientation.y);
        }

        let r = r.sqrt();

        let cos_theta = p.x / r;
        let sin_theta = p.y / r;

        let a = self.get_ea(speed);
        let b = self.get_eb(scale);
        let s = Vector::new(a * cos_theta, b * sin_theta);

        s.transform_to_cartesian_coordinates(center, orientation.x, orientation.y)
    }
}
