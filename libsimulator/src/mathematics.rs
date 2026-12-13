// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::kernel::Vector;

pub const J_EPS: f64 = 0.001;

/// `std::min`: `a` unless `b` is smaller. Other than `f64::min`, this depends on the order of the
/// arguments for NaN and for zeros of different sign.
pub fn min<T: PartialOrd>(a: T, b: T) -> T {
    if b < a { b } else { a }
}

/// `std::max`: `a` unless `b` is larger. Other than `f64::max`, this depends on the order of the
/// arguments for NaN and for zeros of different sign.
pub fn max<T: PartialOrd>(a: T, b: T) -> T {
    if a < b { b } else { a }
}

/// `std::clamp`.
pub fn clamp<T: PartialOrd>(value: T, low: T, high: T) -> T {
    if value < low {
        low
    } else if high < value {
        high
    } else {
        value
    }
}

/// Determines the sign of the number `x`: -1 if `x` is negative, else 1.
pub fn sign(x: f64) -> f64 {
    if x < 0.0 { -1.0 } else { 1.0 }
}

// thanks to Sean Curtis
pub fn hermite_interp(t: f64, x1: f64, x2: f64, y1: f64, y2: f64, dy1: f64, dy2: f64) -> f64 {
    debug_assert!(
        t >= x1 && t <= x2,
        "Can only interpolate values inside the range"
    );
    debug_assert!(x2 > x1, "Intervals must be defined as x1 < x2");

    let scale = x2 - x1;
    let t = (t - x1) / scale;
    let t2 = t * t;
    let t3 = t2 * t;
    let h1 = 2.0 * t3 - 3.0 * t2 + 1.0;
    let h2 = -2.0 * t3 + 3.0 * t2;
    let h3 = t3 - 2.0 * t2 + t;
    let h4 = t3 - t2;
    let left = y1 * h1 + dy1 * h3 * scale;
    let right = y2 * h2 + dy2 * h4 * scale;
    left + right
}

pub fn mollify_e0(
    orientation_to_target: Vector,
    delta_t: f64,
    orientation_delay: i32,
    e0: Vector,
) -> Vector {
    const TAU: f64 = 0.5;
    let new_e0 = orientation_to_target;
    let t = f64::from(orientation_delay) * delta_t;

    // Handover new target
    e0 + (new_e0 - e0) * (1.0 - (-t / TAU).exp())
}
