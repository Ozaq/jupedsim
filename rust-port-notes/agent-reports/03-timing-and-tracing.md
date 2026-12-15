# Timing and tracing

Final report of a subagent of the port, unedited. Its brief follows the report.

The trace is now streamed to a temp file instead of held in memory. I committed it as b3b113118 on rust-port-tracing, on top of f4a087325, and did not push. Only `libsimulator/src/tracing.rs` changed. Clippy `--all-targets -D warnings` and fmt are clean, and `cargo test -p simulator --lib` passes 35 tests (12 timing, 23 tracing). No `jupedsim_trace*` files are left in `$TMPDIR` after the run.

- **Session file:** `enable()` creates `<temp dir>/jupedsim_trace<pid>_<session>_<nanos>.pftrace`. A `BufWriter` appends the process descriptor, each thread descriptor (on that thread's first event) and each event as they happen. The session holds only a reusable scratch buffer, no events.
- **Dump:**
  - **Moving:** `dump_and_reset(f)` flushes and closes the file, then tries `rename`, and falls back to copy plus delete (as in the C++). The temp file is always removed.
  - **Discarding:** `disable()` and `dump_and_reset("")` delete the temp file without logging.
- **Write failure:** The failing writer is dropped and the session stays enabled. The failure is logged once through the error log: "Failed to write Perfetto trace to: <temp path>". The log call happens after the session lock is released, so a callback that calls back into tracing cannot deadlock. Later events skip the write. `dump_and_reset` then logs the usual "Failed to save Perfetto trace to: {filename}", writes nothing and removes the temp file. If the temp file cannot be created, `enable()` logs the same write error and the dump fails the same way.
- **Disabled path:** Unchanged, one atomic load.
- **New tests:**
  - 20,000 events grow the temp file past 100 KB while the session's buffer stays under 1 KB. The dump then decodes to exactly 40,000 events and the temp file is gone.
  - The temp file is gone after a dump, `disable`, `dump_and_reset("")` and a failed save.
  - A broken writer logs one write error, then one save error at dump, and leaves no files.
- **Test hooks:** Three `#[cfg(test)]` helpers (`temp_trace_path`, `scratch_capacity`, `break_writer`) are in `tracing.rs`.
- **Bug fixed along the way:** The first version of the failed-write path left the temp file behind. A test caught it and it is fixed.
- **Trace processor:** `trace_processor` parses the new output with no errors in `stats`. It shows the same slice names, categories, depths and named process and thread tracks as before.

All earlier deviations and open points from my previous report still hold, apart from the in-memory trace and unbounded growth, which are gone.

---

## Brief

You port timing and tracing of JuPedSim from C++ to Rust. Work only in /Users/kkratz/workspaces/jps/worktrees/rust-port-tracing (branch rust-port-tracing). FIRST read RUST-PORT-DESIGN.md (binding; section Tracing) and RUST-PORT-LOG.md there. The foundation exists; libsimulator/src/timing.rs and tracing.rs are skeletons with signatures (adapt if needed, report changes). C++: libsimulator/src/timing.*, tracing.*, python_bindings_jupedsim/trace.cpp; Python users: python_modules/jupedsim/jupedsim/internal/tracing.py and tests/test_timer_profiler.py. Reference build to compare with: ../rust-port-cpp-ref-build (read only; .venv/bin/python with PYTHONPATH=<that build>/stage).

1. timing.rs: same semantics as C++ (names, levels, unknown names, push/pop mismatches, durations and units, error texts), plus a scoped timer guard equivalent to JPS_SCOPED_TIMER_AND_TRACE. The simulation holds the timer in a RefCell and the guard lives across calls that use the same timer, so the guard must not hold a borrow (design that API, e.g. a guard holding &RefCell<Timer> and borrowing only on enter/drop). Nearly free when the level is off or tracing disabled.
2. tracing.rs: replaces the Perfetto SDK by a small hand-written writer of the Perfetto trace protobuf format (TracePacket/TrackEvent/TrackDescriptor, varints; no protobuf dependency): categories "C++" and "Python", nested begin/end slices per thread, timestamps, process/thread names, enable/disable/is_enabled/dump_and_reset with the same observable behaviour as the Profiler class (incl. temp file handling or an equivalent, failures reported via the error log callback with the same text, dump when not enabled writes nothing, existing file overwritten). Thread-safe. The category names stay as in the C++ so existing queries work.
3. Verify the files are valid: use the `perfetto` Python package's trace_processor in a throwaway venv under /private/tmp/claude-501/s/106087972728/scratchpad/tracing if it can run offline after install (it downloads a binary from Google; if that is not possible or looks unsafe, instead decode with the generated protobuf classes from the package or `protoc --decode_raw`), and compare slice names/nesting/categories with a trace of the same Python calls by the C++ build.
4. Rust unit tests for both modules (there is no GTest suite for them) and a check against the expectations in test_timer_profiler.py.

Rules: SPDX headers, idiomatic Rust, clippy (-D warnings) and fmt clean, no unsafe. Only edit timing.rs, tracing.rs, and tests for them (a test module needs declaring in libsimulator/tests/unit/main.rs only if not there; unit tests inside the files are fine). Don't delete C++ sources. Commits: `source /Users/kkratz/workspaces/jps/worktrees/rust-port-build/.venv/bin/activate` first (pre-commit hook, never --no-verify), concise subject, final line `<attribution line>`; never push. Don't edit RUST-PORT-LOG.md.

Final report, concise: API, how validity was verified, observed test counts, deviations from the C++, open points.
