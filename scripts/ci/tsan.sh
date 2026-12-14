#!/usr/bin/env bash
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Runs the tests that use threads under the thread sanitizer. Linux only.
#
# Needs clang and a nightly toolchain with the rust-src component (the standard library is built
# with the sanitizer, too). TOOLCHAIN names the toolchain, `nightly` if unset. Arguments are passed
# to `cargo test`; without any, the tests that use threads run.
#
# Both halves have to be instrumented: the sanitizer sees a race only if both accesses are, and
# the Rust side shares C++ objects between threads (`unsafe impl Sync for Surface`).

set -euo pipefail
cd "$(dirname "$0")/../.."

toolchain=${TOOLCHAIN:-nightly}
target=$(rustc "+$toolchain" -vV | sed -n 's/^host: //p')

rustflags="-Zsanitizer=thread"
if [[ $target == aarch64-* ]]; then
    # The sanitizer calls these atomics before it has set itself up.
    rustflags="$rustflags -Ctarget-feature=-outline-atomics"
fi
export RUSTFLAGS="$rustflags"
# What libcgal/build.rs compiles with, through the `cc` crate.
export CC=${CC:-clang} CXX=${CXX:-clang++}
export CXXFLAGS="-fsanitize=thread -fno-omit-frame-pointer"
export TSAN_OPTIONS="${TSAN_OPTIONS:-second_deadlock_stack=1}"

if (($# == 0)); then
    set -- -p cgal-glue --test surface -p simulator --test unit
fi
# With --target, RUSTFLAGS do not reach build scripts and proc macros, which run on the host.
exec cargo "+$toolchain" test --locked --no-fail-fast -Zbuild-std --target "$target" "$@"
