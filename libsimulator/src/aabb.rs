// SPDX-License-Identifier: LGPL-3.0-or-later
use crate::{
    error::{Error, Result},
    kernel::{Point, Vector},
    line_segment::LineSegment,
    mathematics::{max, min},
};

/// Axis-aligned bounding box. Its boundary belongs to it. Empty by default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    pub xmin: f64,
    pub xmax: f64,
    pub ymin: f64,
    pub ymax: f64,
}

impl Default for Aabb {
    fn default() -> Self {
        Self {
            xmin: f64::MAX,
            xmax: f64::MIN,
            ymin: f64::MAX,
            ymax: f64::MIN,
        }
    }
}

impl Aabb {
    /// The box around two points.
    pub fn new(a: Point, b: Point) -> Self {
        Self::default().extended_by(a).extended_by(b)
    }

    /// The box around all `points`. Fails without points.
    pub fn from_points(points: impl IntoIterator<Item = Point>) -> Result<Self> {
        points
            .into_iter()
            .fold(None, |aabb: Option<Self>, p| {
                Some(aabb.unwrap_or_default().extended_by(p))
            })
            .ok_or_else(|| Error::Internal("Cannot create a AABB from zero points".into()))
    }

    fn extended_by(self, p: Point) -> Self {
        Self {
            xmin: min(p.x, self.xmin),
            xmax: max(p.x, self.xmax),
            ymin: min(p.y, self.ymin),
            ymax: max(p.y, self.ymax),
        }
    }

    pub fn inside(&self, p: Point) -> bool {
        p.x >= self.xmin && p.x <= self.xmax && p.y >= self.ymin && p.y <= self.ymax
    }

    pub fn overlap(&self, other: &Self) -> bool {
        !(self.xmax < other.xmin
            || self.xmin > other.xmax
            || self.ymax < other.ymin
            || self.ymin > other.ymax)
    }

    pub fn intersects(&self, line_segment: LineSegment) -> bool {
        self.intersects_line(line_segment)
            && self.overlap(&Self::new(line_segment.p1, line_segment.p2))
    }

    /// Whether the infinite line through `line_segment` intersects the box.
    fn intersects_line(&self, line_segment: LineSegment) -> bool {
        let base = line_segment.p1;
        let dir = line_segment.p2 - line_segment.p1;
        let n = Vector::new(dir.y, -dir.x);

        let dp1 = n.scalar_product(self.bottom_left() - base);
        let dp2 = n.scalar_product(self.top_right() - base);
        let dp3 = n.scalar_product(self.bottom_right() - base);
        let dp4 = n.scalar_product(self.top_left() - base);

        (dp1 * dp2 <= 0.0) || (dp2 * dp3 <= 0.0) || (dp3 * dp4 <= 0.0)
    }

    pub fn top_left(&self) -> Point {
        Point::new(self.xmin, self.ymax)
    }

    pub fn top_right(&self) -> Point {
        Point::new(self.xmax, self.ymax)
    }

    pub fn bottom_left(&self) -> Point {
        Point::new(self.xmin, self.ymin)
    }

    pub fn bottom_right(&self) -> Point {
        Point::new(self.xmax, self.ymin)
    }
}
