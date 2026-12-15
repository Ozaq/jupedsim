# Simulation core

Final report of a subagent of the port, unedited. Its brief follows the report.

The simulation core is ported completely and matches the C++ bit for bit in every comparison I ran. That is 18,000 random scenarios with 5.49 million compared results. It is also 9-29 % faster than the C++ in whole simulations.

There are 5 commits on rust-port (not pushed, working tree clean):
- f55468ae0 errors of logging callbacks
- 5758e4828 simulation, routes, routing
- 6bc1a863b interior points
- 1b0f034ae differential check
- d70ce4b55 fat LTO

## What exists
- `floorfield_routing_engine.rs`, `route.rs`, `simulation.rs` and `destination.rs` in /Users/kkratz/workspaces/jps/worktrees/rust-port/libsimulator/src have no `todo!()` left and no `unsafe`.
- I compared `simulation.rs` line by line with `simulation.cpp`: order of checks, texts, timer names and levels, id consumption. The function-trace events are named `Simulation::agent` and `Simulation::mark_agent_for_removal`.
- The remaining GTest suites are ported. New test files: `test_reentrancy.rs`, `hooked_model.rs`, `simulation_fixtures.rs`.
- The differential check is /Users/kkratz/workspaces/jps/worktrees/rust-port/scripts/rust_port/simulation_vectors.{cpp,sh} with `random_models.hpp` (shared with `model_vectors.cpp`). The Rust side is `libsimulator/tests/simulation_vectors.rs` plus `tests/vectors/mod.rs`.
- The fixture is 924 KB with 105 scenarios. Regenerating it gives the same file.

**Tests:** `cargo test` gives 536 passed, 0 failed, 0 ignored. The release build with fat LTO also passes. clippy `-D warnings` and fmt are clean.

## Contract changes the PyO3 bindings need to know
- **Log callbacks** return `Result<()>`. Wrap Python exceptions as `Error::External`; they propagate out of `iterate()` as in the C++. The `log_*!` macros, `Vector::guarded_division` and `tracing::dump_and_reset` also return `Result`.
- **`Simulation`** is `Send`, not `Sync`, and its methods take `&self`. Never hold a `Ref` or `RefMut` across a mutating call. Extract Python values before calling `agent_mut`.
- **Error texts** (all `SimulationError`):
  - `{op} is not allowed while {x} is running`
  - `{op} is not allowed in state Closed`
  - Rust only: `{op} is not allowed while data of the simulation is borrowed`
- **`reached_targets()` and `removed_agents()`** return copies.
- **Overload names:** `reroute`, `reroute_to_stage`, `reroute_to_location`, `add_agent`, `add_steered_agent`.
- **`agents_in_range`** returns a Vec. Huge or infinite distances now answer at once, so log entry C3 ("reproduced") is out of date.
- **The floorfield crate changed:** `interior_point` in `libfloorfield/src/geometry.rs`, see finding 1.
- **Root `Cargo.toml`:** release `lto = "fat"`, still `codegen-units = 4`.

## Re-entrancy
Every public method is called from compute, neighbour mapping, seeding and constraint check. A test checks the list of methods against the source. Conflicting borrows come back as `Err`. Also tested: failed mid-steps, errors in callbacks, and a caller or model that keeps a `Ref`.

**V1 (`agent_mut` in callbacks) stays unsupported.** Models hold `&GenericAgent` while they run, so allowing it would need a cell per agent in the hot loops.
- It does work during seeding. Elsewhere it returns `agent is not allowed while ... is running`.
- Custom Python models see no difference, because their agent and state wrappers are read-only.
- The one visible difference is a Python *log callback*, fired by a built-in model during a step or constraint check, that sets `sim.agent(id).state.x`.
  - C++: changes the current generation. Agents computed later in that step see it, then it is discarded. It persists only if the step fails, or if it happened during the check in `add_agent`.
  - Rust: raises `SimulationError`, which fails the `iterate()`.

## C++ tests without a Rust counterpart
By script: 368 C++ tests, 5 without a counterpart. The script first reported 15; I matched the other 10 to renamed Rust tests by hand.

| Test | Reason |
|---|---|
| `TestBoundaryIndexTwoLevelsWithStairs.WriteMesh` | tests CGAL's OBJ writer |
| `CustomModelState.DoesNotSwallowArbitraryTypesImplicitly` | C++ implicit conversions |
| `CustomModelState.FormatsPayloadWithToString` | C++ `to_string` lookup for payloads |
| `GeometryBuilder.PolygonConvertsVerbatim` | conversion between CGAL kernels |
| `Kernel.CgalAccessorsExposeStorage` | CGAL accessors |

The script is not committed: /private/tmp/claude-501/s/106087972728/scratchpad/simulation/unported.py

## Differential results
- **Covered:**
  - all seven models; 8 building types with holes, bottleneck, stairs, stacked floors, two ramps and a U-stair
  - all stage and transition types, steering, all reroutes, adding and removing agents mid-run
  - default, custom, cleared and invalid speed fields, travel times, queries, closing
  - invalid input with error texts, and failures in mid-step
- **Differences:** the replay found none in the port. It did expose the hang and abort in finding 1, which the port shared until I fixed it.
- **C++ failures:** the C++ hung or aborted in 8 scenarios. The rest of those scenarios is not compared.
- **Not covered:**
  - The random scenarios have at most 120 agents; about 1000 agents are only compared by a final position checksum in the benchmark.
  - Scenarios stop once an agent's position is not finite.
  - Excluded inputs: infinite or huge radii for social force and warp driver (C2), and the 520 m walls (C10).
  - Custom models and callbacks into the simulation are only covered by Rust tests.
  - Trace file contents and raw-mesh simulations are not compared.
  - `golden.py` was not run, because there are no bindings yet.

## Performance
1000 agents, single-threaded, two regions with pillars. CPU time in ms per iteration, minimum of 4 alternating rounds. Spotlight was indexing in the background. The C++ is `-O3`, thin LTO.

| Model | C++ | Rust, thin LTO | Rust, fat LTO (now) | Rust / C++ |
|---|---|---|---|---|
| Social force | 1.941 | 1.767 | 1.713 | 0.88 |
| GCFM | 5.216 | 3.994 | 3.934 | 0.75 |
| Collision free speed | 3.492 | 3.011 | 2.902 | 0.83 |
| Tordeux 2016 | 3.185 | 2.732 | 2.646 | 0.83 |
| Motivation CFSM | 3.659 | 3.181 | 3.080 | 0.84 |
| Anticipation velocity | 3.121 | 2.680 | 2.593 | 0.83 |
| Warp driver | 39.320 | 28.728 | 27.818 | 0.71 |

- The earlier measurement (2-18 % slower) covered the models alone, without geometry.
- `codegen-units = 1` brought nothing on top of fat LTO, and fat LTO did not lengthen the benchmark build.
- The two profiles I took (collision free speed, social force) showed no avoidable overhead in the core, so I changed nothing else.

## C++ findings
1. **New: adding a stage can hang forever or abort the process.** If a stage area covers no cell centre, floorfield calls `geo`'s `interior_point`. Its sweep never returns for some ordinary shapes, for example the triangle (0, 0.444), (0, 0), (0.149, 0). It panics for some nearly flat ones, and that panic aborts at the cxx boundary.
   - The Rust port computes the point directly instead. It was bit-identical to `geo` on 33.6 million random polygons, apart from those where `geo` panics.
   - Released versions are affected if they use the same floorfield code; I did not check that.
2. C3 no longer hangs in Rust; see `agents_in_range` above.

## Open points
- RUST-PORT-LOG.md needs the new finding, the changed C3 and the V1 details.
- Run `golden.py` once the bindings exist.

---

## Brief

You port the simulation core of JuPedSim from C++ to Rust, faithfully and bit-identically. Work in /Users/kkratz/workspaces/jps/worktrees/rust-port (branch rust-port; you are the only one editing code there; the main session may commit to RUST-PORT-LOG.md, so commit only your own files). FIRST read RUST-PORT-DESIGN.md (binding, esp. re-entrancy and tracing) and RUST-PORT-LOG.md (deviations V*, C++ findings C*). Primitives, geometry, models, timing/tracing are done and merged; all 433 tests pass. Untouched C++ reference: ../rust-port-cpp-ref (read only), build ../rust-port-cpp-ref-build (libsimulator.a, compile_commands.json).

Port completely:
1. libsimulator/src/floorfield_routing_engine.rs (uses the `floorfield` crate directly; the C++ went through cxx, check that no conversion or error text is lost), route.rs, simulation.rs: no todo!() left. Wire scoped_timer_and_trace with the same names and levels as JPS_SCOPED_TIMER_AND_TRACE in the C++.
2. Remaining GTest suites as Rust tests in libsimulator/tests/unit, same names in snake_case: floorfield, route, routing_engine, routing_target, simulation, stage, and whatever else is still empty. routing_target, stages, StageManager and the tactical, strategical and removal systems were written without behavioural tests: check them line by line against the C++. At the end list every C++ test (all TEST/TEST_F/TEST_P in libsimulator/test) without a Rust counterpart, with the reason; produce that list by script, not from memory.
3. Re-entrancy: which calls the C++ permits during iterate() and from callbacks (check_not_running, check_can_enter, close during iterate, failed steps, exceptions in callbacks), with identical error types and texts. No RefCell panic may be reachable: every conflicting borrow must be a proper Err. Write tests with a custom model that calls back into the simulation through every public method during compute_next_state, neighbour mapping, seeding and constraint checks. Known deviation V1 (agent_mut during callbacks): the C++ allows it. Judge whether it can be supported safely and without cost in hot loops (think about what the Python API lets a user do: python_bindings_jupedsim/simulation.cpp and python_modules/jupedsim/jupedsim/agent.py); if yes do it, if no explain exactly which Python-visible behaviour differs.

Differential check, mandatory, as for geometry and models (see scripts/rust_port/*_vectors.*): a C++ program against the reference libsimulator.a and a Rust counterpart running whole simulations: all seven models, several floors with stairs, holes, all stage types and route transitions (round robin, least targeted, fixed), steering, waypoints/exits with areas in several regions, rerouting, adding/removing agents mid-run, speed fields (default, custom, cleared), travel times, invalid input with error texts, errors in mid-step. Compare per iteration: ids, locations (bits), orientation, states, route progress, records, counts. Use random scenarios with many seeds. Commit a compact fixture (<1 MB) as regression test. Fix every difference, don't explain it away.

Performance: release, whole simulations of about 1000 agents per model, C++ vs Rust single-threaded; profile and remove avoidable overhead in the core where Rust is slower, without changing results or adding parallelism. Report a table. Earlier measurement: models 2-18 % slower than C++ without geometry; the glue is built without cross-language LTO. Look at what is cheap to gain (e.g. profile settings, codegen-units=1, fat LTO, allocator behaviour), but no target-cpu flags and nothing that could change floating point results.

Rules: no behaviour changes; C++ bugs are reproduced and reported, crashes/hangs become errors. SPDX headers, idiomatic Rust, clippy (-D warnings) and fmt clean, no `unsafe` in libsimulator. Shared contract changes minimal and reported. Don't delete C++ sources. Scratch: /private/tmp/claude-501/s/106087972728/scratchpad/simulation. Commits: `source /Users/kkratz/workspaces/jps/worktrees/rust-port-build/.venv/bin/activate` first (pre-commit hook, never --no-verify), concise subjects, final line `<attribution line>`; never push. Don't edit RUST-PORT-LOG.md.

Final report, concise: what exists, contract changes (what the PyO3 bindings need to know), observed test counts, list of unported C++ tests, differential results and what they do not cover, performance table, C++ findings, open points.
