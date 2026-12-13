#!/usr/bin/env bash
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Writes what random simulations do with the C++ core, for the Rust test `simulation_vectors`.
#
# Usage: simulation_vectors.sh <C++ build directory> <output file>
#            [<first scenario> <count> <max agents> <operations> <max iterations at once> \
#             <full|hashed>]
#
# The build directory has to hold a release build of the C++ core made with Ninja or Make. This
# repository no longer has that core: use ../rust-port-cpp-ref-build, the build of the untouched
# checkout ../rust-port-cpp-ref. Both are only read. The
# vectors in libsimulator/tests/data were written with the default numbers. To compare more:
#
#   simulation_vectors.sh <build> /tmp/simulations.txt 10000 500 30 80 40
#   JPS_SIMULATION_VECTORS=/tmp/simulations.txt cargo test --release --test simulation_vectors
#
# Long results are written as hashes. To see what differs, write the scenario with "full". Ids are
# counted from the first scenario on, so they are different then.
set -euo pipefail

build=$(cd "$1" && pwd)
output=$2
first=${3:-0}
count=${4:-105}
agents=${5:-14}
operations=${6:-40}
iterations=${7:-12}
detail=${8:-hashed}
source_file=$(cd "$(dirname "$0")" && pwd)/simulation_vectors.cpp
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

# The compiler, defines, include directories and flags the core was built with.
python3 - "$build/compile_commands.json" > "$work/flags" <<'PYTHON'
import json
import shlex
import sys

with open(sys.argv[1]) as file:
    commands = json.load(file)
command = next(c for c in commands if c["file"].endswith("/libsimulator/src/simulation.cpp"))
arguments = shlex.split(command["command"])
print("\n".join(shlex.quote(a) for a in arguments[: arguments.index("-o")]))
PYTHON

compiler=$(head -n 1 "$work/flags")
tail -n +2 "$work/flags" > "$work/response"
"$compiler" "@$work/response" "$source_file" "$build/lib/libsimulator.a" "$build/lib/libfmt.a" \
    "$build/lib/libfloorfield_cxx.a" "$build/lib/libfloorfield.a" "$build/lib/libperfetto.a" \
    -o "${JPS_KEEP_PROGRAM:-$work/simulation_vectors}"
"${JPS_KEEP_PROGRAM:-$work/simulation_vectors}" "$first" "$count" "$agents" "$operations" \
    "$iterations" "$detail" > "$output"
