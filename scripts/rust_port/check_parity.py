#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Check a recording of the Rust build against one of the C++ build.

    python check_parity.py cpp.npz rust.npz

golden.py compare shows every difference. This one knows the differences that
RUST-PORT-LOG.md lists: V5, V10 and V11 (texts and some types of errors,
non-finite wall queries) and C12 (the order in which a compiler evaluates
arguments decides the numbers of the vertices). It exits with 1 on any other. All arrays have
to agree bit for bit. Both recordings have to come from the same machine: the
results depend on its math library.
"""

import json
import sys
import zlib

import numpy as np

# Wrong arguments: the text lists the C++ signatures in C++ (V10).
TYPE_ERROR = [
    "builtins.TypeError",
    ["TypeError", "Exception", "BaseException", "object"],
]
# Log entries with another text or type of error in Rust (V10, V11).
OTHER_ERROR = {
    "direct.compute_none_step",
    "model.class_not_instance",
    "model.reuse",
}
# Results of wall queries with non-finite numbers, which are errors in Rust (V5).
NON_FINITE_QUERIES = "custom.bad_view_args.results"
# Parameters that lead to such queries. What the C++ does with them depends on
# the compiler and the processor.
NON_FINITE_PARAMETERS = {
    "state.social_force.force_distance=inf",
    "state.social_force.force_distance=nan",
    "state.social_force.radius=nan",
    "state.warp.radius=nan",
}
# Entries that consist of the vertices of a geometry.
VERTEX_LISTS = {
    "add_region.closed_ring",
    "add_region.shapely_with_hole",
    "connect.flat",
}
# Entries that consist of a region, the vertices and the triangles.
REGIONS_WITH_MESH = {
    "connect.ok",
    "connect.reversed_edge",
    "connect.same_height",
}


def read_log(recording, key):
    text = zlib.decompress(recording[key].tobytes()).decode("utf-8")
    return [json.loads(line) for line in text.splitlines()]


def error_of(value):
    """What an entry says about an error, or None if it is none."""
    if isinstance(value, dict):
        if "error" in value:
            return value["error"]
        pairs = value.get("d")
        if pairs and pairs[0][0] == "error":
            return pairs[0][1]
    return None


def without_numbers(log):
    """The entries of a log with vertices in a fixed order and triangles that
    consist of points instead of vertex numbers."""

    def mesh(vertices, triangles):
        points = [[vertices[i] for i in triangle] for triangle in triangles]
        return sorted(vertices, key=str), points

    entries = {entry[0]: entry for entry in log if isinstance(entry, list)}
    for label, entry in entries.items():
        if label.endswith(".vertices"):
            triangles = entries[label.replace(".vertices", ".triangles")]
            entry[1], triangles[1] = mesh(entry[1], triangles[1])
        elif label in VERTEX_LISTS:
            entry[1] = sorted(entry[1], key=str)
        elif label in REGIONS_WITH_MESH:
            region, vertices, triangles = entry[1]
            entry[1] = [region, *mesh(vertices, triangles)]
        elif isinstance(entry[1], dict) and "d" in entry[1]:
            fields = {str(pair[0]): pair for pair in entry[1]["d"]}
            if "vertices" in fields and "triangles" in fields:
                v, t = fields["vertices"], fields["triangles"]
                v[1], t[1] = mesh(v[1], t[1])
    return log


def differences(a, b, label):
    if label in NON_FINITE_PARAMETERS:
        return
    error_a, error_b = error_of(a), error_of(b)
    if error_a is not None and error_b is not None:
        # Type, base classes, text and arguments.
        is_about_arguments = error_a[:2] == error_b[:2] == TYPE_ERROR
        if (
            error_a != error_b
            and not is_about_arguments
            and label not in OTHER_ERROR
        ):
            yield f"{label}: {str(error_a)[:300]} / {str(error_b)[:300]}"
    elif error_b is not None and label == NON_FINITE_QUERIES:
        return
    elif type(a) is type(b) is dict and a.keys() == b.keys():
        for key in a:
            yield from differences(a[key], b[key], label)
    elif type(a) is type(b) is list and len(a) == len(b):
        for x, y in zip(a, b):
            yield from differences(x, y, label)
    elif a != b:
        yield f"{label}: {str(a)[:200]} / {str(b)[:200]}"


def main():
    cpp, rust = (np.load(path) for path in sys.argv[1:3])
    found = [f"{key}: only in one" for key in set(cpp.files) ^ set(rust.files)]
    arrays = logs = 0
    for key in sorted(set(cpp.files) & set(rust.files)):
        if key == "meta" or key.startswith("time::"):
            continue
        a, b = cpp[key], rust[key]
        if key.endswith("::log"):
            logs += 1
            a, b = (without_numbers(read_log(r, key)) for r in (cpp, rust))
            if len(a) != len(b):
                found.append(f"{key}: {len(a)} / {len(b)} entries")
            for x, y in zip(a, b):
                label = x[0] if isinstance(x, list) else ""
                found += [f"{key}: {d}" for d in differences(x, y, label)]
        else:
            arrays += 1
            if a.dtype != b.dtype or a.shape != b.shape:
                found.append(f"{key}: {a.dtype}{a.shape} / {b.dtype}{b.shape}")
            elif a.tobytes() != b.tobytes():
                found.append(f"{key}: values differ")
    print(f"{arrays} arrays and {logs} logs compared, {len(found)} differ")
    print("\n".join(found[:200]))
    return 1 if found or not arrays else 0


if __name__ == "__main__":
    sys.exit(main())
