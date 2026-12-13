// SPDX-License-Identifier: LGPL-3.0-or-later
use std::fmt::{self, Display, Formatter};

use crate::{
    kernel::{Point, Vector, distance_squared},
    mathematics::J_EPS,
};

/// A directed segment. Ordered lexicographically: by the first point, then by the second one.
#[derive(Clone, Copy, Debug, Default, PartialEq, PartialOrd)]
pub struct LineSegment {
    pub p1: Point,
    pub p2: Point,
}

impl LineSegment {
    pub const fn new(p1: Point, p2: Point) -> Self {
        Self { p1, p2 }
    }

    /// The unit normal to the left.
    pub fn normal_vec(self) -> Vector {
        let r = self.p2 - self.p1;
        Vector::new(-r.y, r.x).normalized()
    }

    /// Magnitude of the component of `v` along the segment's normal.
    pub fn normal_comp(self, v: Vector) -> f64 {
        let l = (self.p2 - self.p1).normalized();
        let n = self.normal_vec();

        let alpha = if l.x.abs() < J_EPS {
            v.x / n.x
        } else if l.y.abs() < J_EPS {
            v.y / n.y
        } else {
            l.cross_product(v) / n.cross_product(l)
        };
        alpha.abs()
    }

    /// The point on the segment with the minimum distance to `p`.
    pub fn shortest_point(self, p: Point) -> Point {
        if self.p1 == self.p2 {
            return self.p1;
        }

        let t = self.p1 - self.p2;
        let lambda = (p - self.p2).scalar_product(t) / t.scalar_product(t);
        if lambda < 0.0 {
            self.p2
        } else if lambda > 1.0 {
            self.p1
        } else {
            self.p2 + t * lambda
        }
    }

    /// The distance from the segment to the point `p`.
    pub fn dist_to(self, p: Point) -> f64 {
        self.squared_distance_to(p).sqrt()
    }

    /// `CGAL::squared_distance(Point_2, Segment_2)`.
    fn squared_distance_to(self, p: Point) -> f64 {
        let (source, target) = (self.p1, self.p2);
        let diff = p - source;
        let segment = target - source;
        let d = diff.scalar_product(segment);
        if d <= 0.0 {
            return diff.norm_square();
        }
        let e = segment.scalar_product(segment);
        if d > e {
            return distance_squared(p, target);
        }
        let (a, b, c) = supporting_line(source, target);
        let n = a * p.x + b * p.y + c;
        n * n / (a * a + b * b)
    }

    pub fn length_square(self) -> f64 {
        (self.p1 - self.p2).norm_square()
    }
}

/// The line a x + b y + c = 0 through `p` and `q`, as CGAL computes it for `Line_2(p, q)`.
fn supporting_line(p: Point, q: Point) -> (f64, f64, f64) {
    // The horizontal and vertical line get a special treatment.
    if p.y == q.y {
        if q.x > p.x {
            (0.0, 1.0, -p.y)
        } else if q.x == p.x {
            (0.0, 0.0, 0.0)
        } else {
            (0.0, -1.0, p.y)
        }
    } else if q.x == p.x {
        if q.y > p.y {
            (-1.0, 0.0, p.x)
        } else {
            (1.0, 0.0, -p.x)
        }
    } else {
        let a = p.y - q.y;
        let b = q.x - p.x;
        (a, b, -p.x * a - p.y * b)
    }
}

impl Display for LineSegment {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(f, "LineSegment({}, {})", self.p1, self.p2)
    }
}
