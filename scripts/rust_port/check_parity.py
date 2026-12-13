#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Check a recording of the Rust build against one of the C++ build.

    python check_parity.py cpp.npz rust.npz

golden.py compare shows every difference. This one knows the differences that
RUST-PORT-LOG.md lists as deviations V5, V10 and V11 (texts and some types of
errors, non-finite wall queries) and exits with 1 on any other. All arrays have
to agree bit for bit. Both recordings have to come from the same machine: the
results depend on its math library.
"""

import json
import sys
import zlib

import numpy as np

# Log entries whose error has another type in Rust (V11).
OTHER_TYPE = {
    "state.social_force.radius=nan",
    "state.warp.radius=nan",
    "direct.compute_none_step",
}
# Entries with non-finite wall queries, which are errors in Rust (V5).
NON_FINITE = {"custom.bad_view_args.results"}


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


def differences(a, b, label):
    error_a, error_b = error_of(a), error_of(b)
    if error_a is not None and error_b is not None:
        if error_a[0] != error_b[0] and label not in OTHER_TYPE:
            yield f"{label}: {error_a[0]} / {error_b[0]}"
    elif error_b is not None and label in NON_FINITE:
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
            a, b = read_log(cpp, key), read_log(rust, key)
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
