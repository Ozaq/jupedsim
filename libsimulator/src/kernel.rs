// SPDX-License-Identifier: LGPL-3.0-or-later
//! Points and vectors.
//!
//! The formulas are those of CGAL's `Exact_predicates_inexact_constructions_kernel`, down to the
//! order of the operations, so results have the same bits.

use std::{
    fmt::{self, Display, Formatter},
    ops::{Add, AddAssign, Div, Mul, Neg, Sub},
};

pub use cgal_glue::surface::Point3;

use crate::{error::Result, fmt::FmtDouble, log_warning};

/// Out of line and cold: keeps the formatting code out of every inlined division.
#[cold]
#[inline(never)]
fn warn_small_divisor(f: f64) -> Result<()> {
    log_warning!(
        "Vector::guarded_division dividend {} is too small. Using 1 instead.",
        FmtDouble(f)
    )
}

/// Direction, force, velocity or offset. Defaults to the zero vector.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vector {
    pub x: f64,
    pub y: f64,
}

impl Vector {
    pub const ZERO: Self = Self::new(0.0, 0.0);

    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    pub fn is_zero_length(self) -> bool {
        const EPSILON: f64 = 1e-6;
        self.x.abs() < EPSILON && self.y.abs() < EPSILON
    }

    pub fn is_unit_length(self) -> bool {
        const TOLERANCE: f64 = 1e-9;
        (1.0 - self.norm_square()).abs() <= TOLERANCE
    }

    pub fn norm_square(self) -> f64 {
        self.x * self.x + self.y * self.y
    }

    pub fn norm(self) -> f64 {
        self.norm_square().sqrt()
    }

    /// Norm and direction; (0, (0, 0)) for a vector of length <= epsilon.
    pub fn norm_and_normalized(self) -> (f64, Self) {
        let n = self.norm();
        if n > f64::EPSILON {
            (n, self / n)
        } else {
            (0.0, Self::ZERO)
        }
    }

    /// The direction; (0, 0) for a vector of length <= epsilon.
    pub fn normalized(self) -> Self {
        self.norm_and_normalized().1
    }

    pub fn scalar_product(self, v: Self) -> f64 {
        self.x * v.x + self.y * v.y
    }

    pub fn cross_product(self, v: Self) -> f64 {
        self.determinant(v)
    }

    pub fn determinant(self, v: Self) -> f64 {
        self.x * v.y - v.x * self.y
    }

    /// Rotate ccw by the angle with cosine `c` and sine `s`.
    pub fn rotate(self, c: f64, s: f64) -> Self {
        Self::new(self.x * c - self.y * s, self.x * s + self.y * c)
    }

    pub fn rotate90_deg(self) -> Self {
        Self::new(-self.y, self.x)
    }

    /// From the local system of an ellipse at `center` back to world coordinates.
    pub fn transform_to_cartesian_coordinates(self, center: Point, cphi: f64, sphi: f64) -> Point {
        center + self.rotate(cphi, sphi)
    }

    /// Returns the vector unchanged and logs a warning unless `f` > epsilon^2. Fails only if the
    /// logging callback does.
    pub fn guarded_division(self, f: f64) -> Result<Self> {
        const EPS: f64 = f64::EPSILON * f64::EPSILON;
        if f > EPS {
            return Ok(self / f);
        }
        warn_small_divisor(f)?;
        Ok(self)
    }
}

impl Add for Vector {
    type Output = Self;

    fn add(self, v: Self) -> Self {
        Self::new(self.x + v.x, self.y + v.y)
    }
}

impl AddAssign for Vector {
    fn add_assign(&mut self, v: Self) {
        *self = *self + v;
    }
}

impl Sub for Vector {
    type Output = Self;

    fn sub(self, v: Self) -> Self {
        Self::new(self.x - v.x, self.y - v.y)
    }
}

impl Neg for Vector {
    type Output = Self;

    fn neg(self) -> Self {
        Self::new(-self.x, -self.y)
    }
}

impl Mul<f64> for Vector {
    type Output = Self;

    fn mul(self, f: f64) -> Self {
        Self::new(f * self.x, f * self.y)
    }
}

impl Div<f64> for Vector {
    type Output = Self;

    fn div(self, f: f64) -> Self {
        Self::new(self.x / f, self.y / f)
    }
}

impl Display for Vector {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(f, "({}, {})", FmtDouble(self.x), FmtDouble(self.y))
    }
}

/// Absolute location. Defaults to the origin. Ordered lexicographically: x, then y.
#[derive(Clone, Copy, Debug, Default, PartialEq, PartialOrd)]
pub struct Point {
    pub x: f64,
    pub y: f64,
}

impl Point {
    pub const ORIGIN: Self = Self::new(0.0, 0.0);

    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// Into the local system of an ellipse at `center`, rotated by -phi.
    pub fn transform_to_ellipse_coordinates(self, center: Self, cphi: f64, sphi: f64) -> Vector {
        (self - center).rotate(cphi, -sphi)
    }
}

impl Sub for Point {
    type Output = Vector;

    fn sub(self, p: Self) -> Vector {
        Vector::new(self.x - p.x, self.y - p.y)
    }
}

impl Add<Vector> for Point {
    type Output = Self;

    fn add(self, v: Vector) -> Self {
        Self::new(self.x + v.x, self.y + v.y)
    }
}

impl Sub<Vector> for Point {
    type Output = Self;

    fn sub(self, v: Vector) -> Self {
        Self::new(self.x - v.x, self.y - v.y)
    }
}

impl Display for Point {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(f, "({}, {})", FmtDouble(self.x), FmtDouble(self.y))
    }
}

/// The vector from the origin to `p`.
pub fn offset_from_origin(p: Point) -> Vector {
    Vector::new(p.x, p.y)
}

/// The point reached from the origin by `v`.
pub fn at_offset(v: Vector) -> Point {
    Point::new(v.x, v.y)
}

pub fn midpoint(a: Point, b: Point) -> Point {
    Point::new((a.x + b.x) / 2.0, (a.y + b.y) / 2.0)
}

pub fn distance_squared(a: Point, b: Point) -> f64 {
    (a - b).norm_square()
}

pub fn distance(a: Point, b: Point) -> f64 {
    (a - b).norm()
}

/// Projects `p` onto the XY plane by dropping z.
pub fn onto_xy(p: Point3) -> Point {
    Point::new(p.x, p.y)
}
