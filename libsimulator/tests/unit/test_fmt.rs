// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not in the C++ suite. The reference vectors compare many more values to {fmt}.
use simulator::fmt::{FmtDouble, FmtFixed};

#[test]
fn doubles_look_like_those_of_the_cpp_library() {
    for (value, expected) in [
        (0.0, "0"),
        (-0.0, "-0"),
        (1.0, "1"),
        (-2.5, "-2.5"),
        (0.1, "0.1"),
        (1e-4, "0.0001"),
        (1e-5, "1e-05"),
        (1.25e-7, "1.25e-07"),
        (1e15, "1000000000000000"),
        (1234567890123456.0, "1234567890123456"),
        (1e16, "1e+16"),
        (1e20, "1e+20"),
        (-1.5e300, "-1.5e+300"),
        (5e-324, "5e-324"),
        // Halfway between ...122.2 and ...122.3.
        (657052344972122.25, "657052344972122.2"),
        (f64::INFINITY, "inf"),
        (f64::NEG_INFINITY, "-inf"),
        (f64::NAN, "nan"),
    ] {
        assert_eq!(FmtDouble(value).to_string(), expected);
    }
}

#[test]
fn fixed_notation_has_six_decimals() {
    assert_eq!(FmtFixed(1.5).to_string(), "1.500000");
    assert_eq!(FmtFixed(-1e-7).to_string(), "-0.000000");
    assert_eq!(FmtFixed(f64::NAN).to_string(), "nan");
}
