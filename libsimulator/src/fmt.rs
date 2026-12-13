// SPDX-License-Identifier: LGPL-3.0-or-later
//! Numbers in messages, written like the C++ library {fmt} does.

use std::fmt::{self, Display, Formatter};

use crate::kernel::Vector;

/// Displays a double like `fmt::format("{}", value)`: the shortest decimal that reads back to the
/// same double, without a trailing `.0`, with an exponent of at least two digits if the exponent
/// is below -4 or above 15 (`1e-05`, `1.5e+20`), and `inf` or `nan`, with a sign if it is set.
///
/// Use it for every double in a message: Rust's own `Display` never writes an exponent.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FmtDouble(pub f64);

impl Display for FmtDouble {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let value = self.0;
        if value.is_sign_negative() {
            f.write_str("-")?;
        }
        if value.is_nan() {
            return f.write_str("nan");
        }
        if value.is_infinite() {
            return f.write_str("inf");
        }
        let magnitude = value.abs();
        if magnitude == 0.0 {
            return f.write_str("0");
        }
        let (digits, exponent) = shortest_digits(magnitude).ok_or(fmt::Error)?;
        if !(-4..16).contains(&exponent) {
            let (first, rest) = digits.split_at(1);
            let point = if rest.is_empty() { "" } else { "." };
            let sign = if exponent < 0 { '-' } else { '+' };
            return write!(f, "{first}{point}{rest}e{sign}{:02}", exponent.abs());
        }
        if exponent < 0 {
            let zeros = exponent.unsigned_abs() as usize - 1;
            return write!(f, "0.{:0<zeros$}{digits}", "");
        }
        let integer_digits = exponent as usize + 1;
        match digits.split_at_checked(integer_digits) {
            Some((integer, "")) => f.write_str(integer),
            Some((integer, fraction)) => write!(f, "{integer}.{fraction}"),
            None => write!(f, "{digits:0<integer_digits$}"),
        }
    }
}

/// A value in a message or in the text of a state.
#[diagnostic::on_unimplemented(
    message = "it is not defined how a value of type `{Self}` is printed",
    note = "if this is a field of a `model_state!` table: leave out its `printed as`, or implement \
            `Printed` for the type in libsimulator/src/fmt.rs"
)]
pub trait Printed {
    fn printed(&self) -> impl Display;
}

impl Printed for f64 {
    fn printed(&self) -> impl Display {
        FmtDouble(*self)
    }
}

impl Printed for i32 {
    fn printed(&self) -> impl Display {
        self
    }
}

impl Printed for Vector {
    fn printed(&self) -> impl Display {
        self
    }
}

/// The shortest decimal digits that read back to `value`, and the exponent of the first one. Of
/// several, those closest to `value`. If there are two, the even ones, where Rust takes the larger
/// ones.
fn shortest_digits(value: f64) -> Option<(String, i32)> {
    let scientific = format!("{value:e}");
    let (mantissa, exponent) = scientific.split_once('e')?;
    let digits = mantissa.replace('.', "");
    let exponent = exponent.parse().ok()?;

    if digits.ends_with(['1', '3', '5', '7', '9']) {
        // Does the value lie exactly between these digits and the next smaller ones? Exact values
        // that end in a 5 after up to 17 digits are followed by zeros only; 60 digits suffice to
        // tell.
        let smaller = format!("{}", digits.parse::<u64>().ok()? - 1);
        let exact = format!("{value:.60e}").replace('.', "");
        let halfway = exact
            .strip_prefix(&smaller)
            .and_then(|rest| rest.strip_prefix('5'))
            .and_then(|rest| rest.split('e').next())
            .is_some_and(|rest| rest.bytes().all(|digit| digit == b'0'));
        if smaller.len() == digits.len() && halfway {
            let scale = exponent - (digits.len() as i32 - 1);
            if format!("{smaller}e{scale}").parse() == Ok(value) {
                return Some((smaller, exponent));
            }
        }
    }
    Some((digits, exponent))
}

/// Displays a double like `fmt::format("{:f}", value)`: with six decimals.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FmtFixed(pub f64);

impl Display for FmtFixed {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        if self.0.is_finite() {
            write!(f, "{:.6}", self.0)
        } else {
            FmtDouble(self.0).fmt(f)
        }
    }
}
