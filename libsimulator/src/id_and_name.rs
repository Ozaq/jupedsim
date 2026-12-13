// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::Display;

/// `id`, followed by `name`, e.g. "3 (name='wp1')", or "3 (name='')" without one. Messages put
/// the kind in front: "Target 3 (name='wp1') is an exit".
pub fn id_and_name(id: impl Display, name: &str) -> String {
    format!("{id} (name='{name}')")
}
