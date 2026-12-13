// SPDX-License-Identifier: LGPL-3.0-or-later
use proptest::prelude::*;
use simulator::fmt::FmtDouble;

use crate::common::config;

/// Doubles of every kind: any bits, short decimals, halves, and the neighbours of the powers of
/// ten where the notation changes.
fn doubles() -> impl Strategy<Value = f64> {
    prop_oneof![
        4 => any::<u64>().prop_map(f64::from_bits),
        3 => (-99_999_999_i64..=99_999_999, -330_i32..=308).prop_map(|(digits, exponent)| {
            format!("{digits}e{exponent}").parse().expect("a decimal is a double")
        }),
        2 => (any::<i32>(), 0_u32..60).prop_map(|(whole, shift)| {
            f64::from(whole) / 2.0_f64.powi(shift as i32)
        }),
        1 => (-3_i64..=3, prop::sample::select(vec![-5, -4, 14, 15, 16, 17])).prop_map(
            |(step, exponent)| {
                let power = 10.0_f64.powi(exponent);
                f64::from_bits(power.to_bits().wrapping_add_signed(step))
            }
        ),
    ]
}

/// The digits of `text`, without sign, point, zeros in front, and exponent.
fn significant_digits(text: &str) -> usize {
    let mantissa = text.split('e').next().unwrap_or(text);
    let digits: String = mantissa.chars().filter(char::is_ascii_digit).collect();
    let digits = digits.trim_start_matches('0');
    // Zeros before the point that belong to the exponent are no digits.
    if mantissa.contains('.') {
        digits.len()
    } else {
        digits.trim_end_matches('0').len().max(1)
    }
}

proptest! {
    #![proptest_config(config(20_000))]

    #[test]
    fn reads_back_as_the_same_double(value in doubles()) {
        let text = FmtDouble(value).to_string();
        if value.is_nan() {
            prop_assert_eq!(text.trim_start_matches('-'), "nan");
        } else {
            let read: f64 = text.parse().map_err(|error| {
                TestCaseError::fail(format!("'{text}' does not parse: {error}"))
            })?;
            prop_assert_eq!(read.to_bits(), value.to_bits(), "{}", text);
        }
    }

    /// No other decimal that reads back as the same double is shorter, and the notation follows
    /// the exponent: scientific below 1e-4 and from 1e16.
    #[test]
    fn is_the_shortest_and_scientific_outside_the_middle(value in doubles()) {
        prop_assume!(value.is_finite() && value != 0.0);
        let text = FmtDouble(value).to_string();
        let rust = format!("{:e}", value.abs());
        let exponent: i32 = rust.split('e').nth(1).unwrap().parse().unwrap();
        prop_assert_eq!(text.contains('e'), !(-4..16).contains(&exponent), "{}", text);
        prop_assert!(
            significant_digits(&text) <= significant_digits(&rust),
            "'{}' is longer than '{}'", text, rust
        );
        prop_assert_eq!(text.starts_with('-'), value < 0.0);
        if !text.contains('e') && text.contains('.') {
            prop_assert!(!text.ends_with('0') && !text.ends_with('.'), "{}", text);
        }
        if let Some((_, power)) = text.split_once('e') {
            prop_assert!(power.len() >= 3, "{}", text);
        }
    }
}
