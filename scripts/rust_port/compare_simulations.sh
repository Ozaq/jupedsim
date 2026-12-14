#!/usr/bin/env bash
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Compares many random simulations of the C++ core to the Rust one.
#
# Usage: compare_simulations.sh <C++ build directory> <first scenario> <count>
#
# The C++ hangs or aborts in about one of 1000 scenarios (C13 in RUST-PORT-LOG.md). Such a scenario is
# compared up to there, and the recording goes on with the next one. Needs `timeout`, which macOS does
# not have.
set -euo pipefail

build=$(cd "$1" && pwd)
first=$2
end=$(($2 + $3))
here=$(cd "$(dirname "$0")" && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
export JPS_SIMULATION_VECTORS=$work/vectors
cd "$here/../.."

while [ "$first" -lt "$end" ]; do
    # When it hangs it also takes all memory it can get, which once ended the whole CI runner.
    (
        ulimit -v 4000000
        timeout 300 "$here/simulation_vectors.sh" "$build" "$work/vectors" "$first" $((end - first)) \
            20 60 20 2> "$work/errors"
    ) || echo "The C++ failed or hung."
    # It may have been stopped within a line.
    if [ -n "$(tail -c 1 "$work/vectors")" ]; then
        sed -i '$d' "$work/vectors"
    fi
    last=$(grep '^scenario ' "$work/vectors" | tail -n 1 | cut -d ' ' -f 2) || {
        cat "$work/errors"
        exit 1
    }
    echo "Scenarios $first to $last"
    cargo test --release --locked -p simulator --test simulation_vectors -- --include-ignored \
        --nocapture 2> /dev/null | grep -E "compared|did not return|panicked|^test result" | cut -c 1-300
    first=$((last + 1))
done
