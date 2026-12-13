// SPDX-License-Identifier: LGPL-3.0-or-later
//! Geometry on whole numbers, which cannot be off by a rounding.

/// A point, in a unit that the test chooses.
pub type Unit = (i64, i64);

/// Twice the area of the triangle `o`, `a`, `b`: positive if it turns counterclockwise.
pub fn cross(o: Unit, a: Unit, b: Unit) -> i128 {
    let (ax, ay) = (i128::from(a.0 - o.0), i128::from(a.1 - o.1));
    let (bx, by) = (i128::from(b.0 - o.0), i128::from(b.1 - o.1));
    ax * by - ay * bx
}

/// Whether `p` lies in the box that has `a` and `b` as corners.
pub fn on_box(p: Unit, a: Unit, b: Unit) -> bool {
    a.0.min(b.0) <= p.0 && p.0 <= a.0.max(b.0) && a.1.min(b.1) <= p.1 && p.1 <= a.1.max(b.1)
}

/// Whether two closed segments, points included, have a common point.
pub fn touch((a, b): (Unit, Unit), (c, d): (Unit, Unit)) -> bool {
    let (abc, abd) = (cross(a, b, c).signum(), cross(a, b, d).signum());
    let (cda, cdb) = (cross(c, d, a).signum(), cross(c, d, b).signum());
    (abc * abd < 0 && cda * cdb < 0)
        || (abc == 0 && on_box(c, a, b))
        || (abd == 0 && on_box(d, a, b))
        || (cda == 0 && on_box(a, c, d))
        || (cdb == 0 && on_box(b, c, d))
}
