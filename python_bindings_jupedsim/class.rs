// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::{PyClass, prelude::*, types::PyMappingProxy};

/// Adds the class `T` to the module. Users can assign to its attributes `writable`.
///
/// Its attributes become what they are in classes written in Python: `property` objects, which users
/// and tools recognise. CPython's own descriptors for native attributes do the work.
pub fn add_class<T: PyClass>(m: &Bound<'_, PyModule>, writable: &[&str]) -> PyResult<()> {
    m.add_class::<T>()?;
    let py = m.py();
    let class = py.get_type::<T>();
    let native = py.import("types")?.getattr("GetSetDescriptorType")?;
    let members = class.getattr("__dict__")?.cast_into::<PyMappingProxy>()?;
    for member in members.items()? {
        let (name, descriptor): (String, Bound<'_, PyAny>) = member.extract()?;
        // The others are such as __weakref__.
        if name.starts_with("__") || !descriptor.is_instance(&native)? {
            continue;
        }
        let set = if writable.contains(&name.as_str()) {
            Some(descriptor.getattr("__set__")?)
        } else {
            None
        };
        let get = descriptor.getattr("__get__")?;
        let doc: Option<String> = descriptor.getattr("__doc__")?.extract()?;
        let none = py.None();
        // Without a text the property would take that of `get`.
        let arguments = (get, set, none, doc.unwrap_or_default());
        let property = py
            .import("builtins")?
            .getattr("property")?
            .call1(arguments)?;
        // As if it was assigned in the body of the class. For messages, since Python 3.13.
        if property.hasattr("__set_name__")? {
            property.call_method1("__set_name__", (&class, &name))?;
        }
        class.setattr(&name, property)?;
    }
    Ok(())
}
