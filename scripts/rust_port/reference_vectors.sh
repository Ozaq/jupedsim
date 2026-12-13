#!/usr/bin/env bash
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Writes test vectors of the C++ primitives for the Rust test `reference_vectors`.
#
# Usage: reference_vectors.sh <C++ build directory> <output file> [rounds]
#
# The build directory has to hold a release build of the C++ core made with Ninja or Make. This
# repository no longer has that core: use ../rust-port-cpp-ref-build, the build of the untouched
# checkout ../rust-port-cpp-ref. Both are only read. The
# vectors in libsimulator/tests/data were written with 40 rounds. To compare more:
#
#   reference_vectors.sh <build> /tmp/vectors.txt 20000
#   JPS_REFERENCE_VECTORS=/tmp/vectors.txt cargo test --release --test reference_vectors
set -euo pipefail

build=$(cd "$1" && pwd)
output=$2
rounds=${3:-40}
source_file=$(cd "$(dirname "$0")" && pwd)/reference_vectors.cpp
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

# The compiler, defines, include directories and flags the core was built with.
python3 - "$build/compile_commands.json" > "$work/flags" <<'PYTHON'
import json
import shlex
import sys

with open(sys.argv[1]) as file:
    commands = json.load(file)
command = next(c for c in commands if c["file"].endswith("/libsimulator/src/polygon.cpp"))
arguments = shlex.split(command["command"])
print("\n".join(shlex.quote(a) for a in arguments[: arguments.index("-o")]))
PYTHON

compiler=$(head -n 1 "$work/flags")
tail -n +2 "$work/flags" > "$work/response"
"$compiler" "@$work/response" "$source_file" "$build/lib/libsimulator.a" "$build/lib/libfmt.a" \
    -o "$work/reference_vectors"
"$work/reference_vectors" "$rounds" > "$output"
