// SPDX-License-Identifier: LGPL-3.0-or-later
//! What is accepted as a number, a point, a polygon, ... in an argument.
//!
//! This is more than the conversions of PyO3 accept, e.g. anything with two numbers is a point, and a
//! value that does not fit is always a `TypeError`.

use pyo3::{
    IntoPyObjectExt,
    exceptions::PyTypeError,
    intern,
    prelude::*,
    types::{
        PyByteArray, PyBytes, PyDict, PyFloat, PyFrozenSet, PyInt, PyList, PySet, PyString, PyTuple,
    },
};
use simulator::{
    kernel::{Point, Point3, Vector},
    line_segment::LineSegment,
    polygon::{PolyWithHoles, Ring},
};

/// A type that can be an argument.
pub trait Load: Sized {
    /// Completes "expected ..." in messages.
    fn expected() -> String;

    /// `None` if `object` is something else. What code of the user raises on the way is passed on.
    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>>;
}

/// An argument that is converted by [`Load`].
pub struct Arg<T>(pub T);

impl<'py, T: Load> FromPyObject<'_, 'py> for Arg<T> {
    type Error = PyErr;

    fn extract(object: Borrowed<'_, 'py, PyAny>) -> PyResult<Self> {
        argument(&object).map(Self)
    }
}

/// The same for `#[pyo3(from_py_with = argument)]`, which parameters with defaults need.
pub fn argument<T: Load>(object: &Bound<'_, PyAny>) -> PyResult<T> {
    T::load(object)?.ok_or_else(|| {
        PyTypeError::new_err(format!(
            "expected {}, got {}",
            T::expected(),
            shortened(describe(object)),
        ))
    })
}

/// Best-effort "<repr> (of type <T>)" for an object that failed a conversion. The diagnostics run
/// Python code on the offending object; they must not be able to replace the error they describe.
pub fn describe(object: &Bound<'_, PyAny>) -> String {
    let type_name = object.get_type().name();
    let type_name = type_name.map_or("<unknown>".to_owned(), |name| name.to_string());
    let repr = object.repr().and_then(|repr| repr.extract::<String>());
    let repr = repr.unwrap_or_else(|_| "<unprintable>".to_owned());
    format!("{repr} (of type {type_name})")
}

fn shortened(text: String) -> String {
    const KEPT: usize = 200;
    let count = text.chars().count();
    if count <= 2 * KEPT {
        return text;
    }
    let start: String = text.chars().take(KEPT).collect();
    let end: String = text.chars().skip(count - KEPT).collect();
    format!("{start} ... {end}")
}

impl Load for f64 {
    fn expected() -> String {
        "a number".to_owned()
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        Ok(object.extract().ok())
    }
}

/// Floats are no integers, even if they are whole. Everything else that calls itself an integer,
/// or can be converted to one, is.
macro_rules! load_integer {
    ($($integer:ty: $expected:literal),*) => {$(
        impl Load for $integer {
            fn expected() -> String {
                $expected.to_owned()
            }

            fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
                if object.is_instance_of::<PyFloat>() {
                    return Ok(None);
                }
                if let Ok(value) = object.extract() {
                    return Ok(Some(value));
                }
                let py = object.py();
                let convertible = object.hasattr(intern!(py, "__int__")).unwrap_or(false);
                if !convertible || object.is_instance_of::<PyInt>() {
                    return Ok(None);
                }
                let converted = py.get_type::<PyInt>().call1((object,));
                Ok(converted.ok().and_then(|value| value.extract().ok()))
            }
        }
    )*};
}

load_integer! {
    i32: "an integer",
    i64: "an integer",
    u64: "a non-negative integer",
    usize: "a non-negative integer"
}

impl Load for String {
    fn expected() -> String {
        "a string".to_owned()
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        if let Ok(text) = object.cast::<PyString>() {
            return Ok(text.extract().ok());
        }
        let bytes = if let Ok(bytes) = object.cast::<PyBytes>() {
            bytes.as_bytes().to_vec()
        } else if let Ok(bytes) = object.cast::<PyByteArray>() {
            bytes.to_vec()
        } else {
            return Ok(None);
        };
        Ok(Self::from_utf8(bytes).ok())
    }
}

impl<T: Load> Load for Option<T> {
    fn expected() -> String {
        format!("{} or None", T::expected())
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        if object.is_none() {
            return Ok(Some(None));
        }
        Ok(T::load(object)?.map(Some))
    }
}

impl Load for Py<PyAny> {
    fn expected() -> String {
        "an object".to_owned()
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        Ok(Some(object.clone().unbind()))
    }
}

/// A callable object.
pub struct Callable(pub Py<PyAny>);

impl Load for Callable {
    fn expected() -> String {
        "a callable".to_owned()
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        Ok(object.is_callable().then(|| Self(object.clone().unbind())))
    }
}

/// Whether `object` has items in an order, which is not more than `object[i]`: arrays and the
/// coordinates of shapely have it, but are no `collections.abc.Sequence`.
fn is_sequence(object: &Bound<'_, PyAny>) -> bool {
    if object.is_instance_of::<PyTuple>() || object.is_instance_of::<PyList>() {
        return true;
    }
    let type_ = object.get_type();
    !object.is_instance_of::<PyDict>()
        && type_
            .hasattr(intern!(object.py(), "__getitem__"))
            .unwrap_or(false)
}

/// What is accepted besides sequences where the number of items does not matter.
fn is_iterable(object: &Bound<'_, PyAny>) -> bool {
    if object.is_instance_of::<PySet>() || object.is_instance_of::<PyFrozenSet>() {
        return true;
    }
    const OTHERS: [&str; 6] = [
        "generator",
        "dict_keys",
        "dict_values",
        "dict_items",
        "map",
        "zip",
    ];
    let name = object.get_type().name();
    name.is_ok_and(|name| OTHERS.iter().any(|other| name == *other))
}

/// The items of `object` if it is a sequence of `N`.
fn items<'py, const N: usize>(
    object: &Bound<'py, PyAny>,
) -> PyResult<Option<[Bound<'py, PyAny>; N]>> {
    if let Ok(tuple) = object.cast_exact::<PyTuple>() {
        let items: Result<Vec<_>, _> = Ok::<_, PyErr>(tuple.iter().collect());
        return Ok(items?.try_into().ok());
    }
    if !is_sequence(object) || object.len()? != N {
        return Ok(None);
    }
    let items: Vec<_> = (0..N)
        .map(|i| object.get_item(i))
        .collect::<PyResult<_>>()?;
    Ok(items.try_into().ok())
}

/// `N` numbers.
pub struct Numbers<const N: usize>(pub [f64; N]);

impl<const N: usize> Load for Numbers<N> {
    fn expected() -> String {
        format!("{N} numbers")
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        let Some(items) = items::<N>(object)? else {
            return Ok(None);
        };
        let mut numbers = [0.0; N];
        for (number, item) in numbers.iter_mut().zip(&items) {
            match f64::load(item)? {
                Some(value) => *number = value,
                None => return Ok(None),
            }
        }
        Ok(Some(Self(numbers)))
    }
}

/// `N` numbers as coordinates. Bytes are sequences of numbers, too, but no coordinates.
fn coordinates<const N: usize>(object: &Bound<'_, PyAny>) -> PyResult<Option<[f64; N]>> {
    if object.is_instance_of::<PyBytes>() {
        return Ok(None);
    }
    Ok(Numbers::load(object)?.map(|Numbers(numbers)| numbers))
}

impl Load for Point {
    fn expected() -> String {
        "a point (x, y)".to_owned()
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        Ok(coordinates(object)?.map(|[x, y]| Self::new(x, y)))
    }
}

impl Load for Vector {
    fn expected() -> String {
        "a vector (x, y)".to_owned()
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        Ok(coordinates(object)?.map(|[x, y]| Self::new(x, y)))
    }
}

impl Load for Point3 {
    fn expected() -> String {
        "a point (x, y, z)".to_owned()
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        Ok(coordinates(object)?.map(|[x, y, z]| Self { x, y, z }))
    }
}

impl<A: Load, B: Load> Load for (A, B) {
    fn expected() -> String {
        format!("a pair of {} and {}", A::expected(), B::expected())
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        let Some([a, b]) = items(object)? else {
            return Ok(None);
        };
        let Some(a) = A::load(&a)? else {
            return Ok(None);
        };
        Ok(B::load(&b)?.map(|b| (a, b)))
    }
}

impl Load for LineSegment {
    fn expected() -> String {
        "a line segment ((x1, y1), (x2, y2))".to_owned()
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        Ok(Load::load(object)?.map(|(p1, p2)| Self::new(p1, p2)))
    }
}

impl<T: Load> Load for Vec<T> {
    fn expected() -> String {
        format!("a sequence where every item is {}", T::expected())
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        if object.is_instance_of::<PyString>() || object.is_instance_of::<PyBytes>() {
            return Ok(None);
        }
        if !is_sequence(object) && !is_iterable(object) {
            return Ok(None);
        }
        let mut items = Self::with_capacity(object.len().unwrap_or(0));
        for item in object.try_iter()? {
            match T::load(&item?)? {
                Some(item) => items.push(item),
                None => return Ok(None),
            }
        }
        Ok(Some(items))
    }
}

/// Shapely rings repeat their first vertex as their last, those of the simulator must not.
pub fn drop_closing_vertex(ring: &mut Ring) {
    if let [first, .., last] = ring[..]
        && (last - first).is_zero_length()
    {
        ring.pop();
    }
}

/// A `shapely.Polygon`, or anything that looks like one.
impl Load for PolyWithHoles {
    fn expected() -> String {
        "a shapely.Polygon".to_owned()
    }

    fn load(object: &Bound<'_, PyAny>) -> PyResult<Option<Self>> {
        let py = object.py();
        let ring = |ring: &Bound<'_, PyAny>| -> PyResult<Option<Ring>> {
            let Ok(coordinates) = ring.getattr(intern!(py, "coords")) else {
                return Ok(None);
            };
            let mut ring = Ring::load(&coordinates)?;
            if let Some(ring) = &mut ring {
                drop_closing_vertex(ring);
            }
            Ok(ring)
        };
        let (Ok(exterior), Ok(interiors)) = (
            object.getattr(intern!(py, "exterior")),
            object.getattr(intern!(py, "interiors")),
        ) else {
            return Ok(None);
        };
        if !is_sequence(&interiors) {
            return Ok(None);
        }
        let Some(outer) = ring(&exterior)? else {
            return Ok(None);
        };
        let mut holes = Vec::new();
        for interior in interiors.try_iter()? {
            match ring(&interior?)? {
                Some(hole) => holes.push(hole),
                None => return Ok(None),
            }
        }
        Ok(Some(Self { outer, holes }))
    }
}

pub fn xy(v: Vector) -> (f64, f64) {
    (v.x, v.y)
}

pub fn point_xy(p: Point) -> (f64, f64) {
    (p.x, p.y)
}

pub fn point_xyz(p: &Point3) -> (f64, f64, f64) {
    (p.x, p.y, p.z)
}

/// `values` as Python prints them, e.g. `3.0`, not `3`.
pub fn repr<'py>(value: impl IntoPyObject<'py>, py: Python<'py>) -> PyResult<String> {
    value.into_bound_py_any(py)?.repr()?.extract()
}
