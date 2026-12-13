#!/usr/bin/env bash
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Writes what the C++ geometry answers about random geometries for the Rust test `geometry_vectors`.
#
# Usage: geometry_vectors.sh <C++ build directory> <output file>
#                            [first case] [cases] [questions] [--full] [--wild]
#
# The build directory has to hold a release build of the C++ core made with Ninja or Make. This
# repository no longer has that core: use ../rust-port-cpp-ref-build, the build of the untouched
# checkout ../rust-port-cpp-ref. Both are only read. The
# vectors in libsimulator/tests/data were written without further arguments. --full writes long
# answers in full, not as hash. --wild asks for values that are huge or not finite. To compare more:
#
#   geometry_vectors.sh <build> /tmp/vectors.txt 1 6000 10
#   JPS_GEOMETRY_VECTORS=/tmp/vectors.txt cargo test --release --test geometry_vectors
set -euo pipefail

build=$(cd "$1" && pwd)
output=$2
arguments=("${@:3}")
if [ ${#arguments[@]} -eq 0 ]; then
    arguments=(1 150 4)
fi
source_file=$(cd "$(dirname "$0")" && pwd)/geometry_vectors.cpp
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
    -o "$work/geometry_vectors"
"$work/geometry_vectors" "${arguments[@]}" > "$output"
