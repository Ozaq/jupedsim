// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{line_segment::LineSegment, predicates};

/// Whether the segments have a point in common. Exact.
pub fn intersects(l1: LineSegment, l2: LineSegment) -> bool {
    predicates::do_intersect(l1, l2)
}
