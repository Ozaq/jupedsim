#!/usr/bin/env bash
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Writes what the operational models of the C++ core do, for the Rust test `model_vectors`.
#
# Usage: model_vectors.sh <C++ build directory> <output file> [<parts per model> <agents> <steps>]
#
# The build directory has to hold a release build of the C++ core made with Ninja or Make. This
# repository no longer has that core: use ../rust-port-cpp-ref-build, the build of the untouched
# checkout ../rust-port-cpp-ref. Both are only read. The
# vectors in libsimulator/tests/data were written with the default numbers. To compare more:
#
#   model_vectors.sh <build> /tmp/models.txt 100 40 50
#   JPS_MODEL_VECTORS=/tmp/models.txt cargo test --release --test model_vectors
set -euo pipefail

build=$(cd "$1" && pwd)
output=$2
parts=${3:-24}
agents=${4:-7}
steps=${5:-2}
source_file=$(cd "$(dirname "$0")" && pwd)/model_vectors.cpp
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
    "$build/lib/libfloorfield_cxx.a" "$build/lib/libfloorfield.a" "$build/lib/libperfetto.a" \
    -o "$work/model_vectors"
"$work/model_vectors" "$parts" "$agents" "$steps" > "$output"
