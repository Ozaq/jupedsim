# Rust port: development log

What was done, why, and how it was checked. The design is in `RUST-PORT-DESIGN.md`.
Base: `upstream/master` @ 471f1ef12. Branch: `rust-port`, local only. Started 2026-12-13.

## Plan

| # | Task | Depends on | Who |
|---|------|-----------|-----|
| 1 | Foundation: workspace, primitives, errors, ids, CGAL glue build proof | – | opus, high |
| 2 | Golden trajectory harness against the C++ build | – | sonnet, medium |
| 3 | Geometry: glue, mesh tables, builder, region split, locations, boundary index | 1 | opus, high |
| 4 | Agents, agent view, seven built-in models | 1 | opus, medium |
| 5 | Routing, routes, stages, systems, simulation | 3, 4 | opus, high |
| 6 | Timing, tracing, logging | 1 | sonnet, medium |
| 7 | PyO3 bindings, stubs, custom Python models | 5, 6 | opus, high |
| 8 | Parity: Python tests, golden runs, differential fuzzing | 7 | opus, high |
| 9 | Remove the C++ core, maturin packaging, docs, remesh tool | 8 | sonnet, high |
| 10 | Independent review, fixes, benchmarks, final report | 9 | opus, high |

Parallel tasks work in their own git worktree on their own branch; the main session reviews and
merges them.

## Decisions

Questions asked before the start, and the answers:

| Question | Answer |
|---|---|
| What should the experiment tell? | Is Rust viable; can an agent do it |
| How close must trajectories be? | Bit-identical |
| End state? | C++ gone, maturin |
| Code structure? | Same structure, Rust idioms |

D1. **CGAL line.** Coarse calls around exact constructions, Rust for everything else. The September
study (`rust-port-feasibility.md`) expected two build-time calls; multi-floor geometry has since
made CGAL a runtime dependency (shortest paths, portal visibility, AABB tree), so the glue is larger
and permanent.

D2. **`Location` without a pointer.** It carries a geometry id; methods take `&Geometry`. Keeps it
`Copy` and avoids a reference count update per agent copy.

D3. **`RefCell`s inside `Simulation`** instead of `&mut self`, because Python models may read the
simulation while it iterates.

D4. **Perfetto SDK replaced** by a small Rust writer. 11 MB of C++ for begin/end events did not seem
worth a second C++ dependency.

D5. **Stubs checked in** rather than generated: pybind11-stubgen cannot type PyO3 signatures.

## Deviations from the C++

(none yet)

## C++ findings

Bugs or oddities in the original, reproduced on purpose unless stated otherwise. "Confirmed" means
the main session reproduced it; the others are as reported by the harness agent.

| # | Finding | In Rust |
|---|---|---|
| C1 | `Region.at("a", 1)` and `Region.at(None, 1)` crash the interpreter with a segfault (first one confirmed) | must raise instead; a crash is not reproduced |
| C2 | `add_agent` with `radius=inf` segfaults for the social force and warp driver models | to be decided when the cause is known |
| C3 | `agents_in_range(loc, d)` practically hangs for `d` >= 1e6 or `inf`: it visits every grid cell in range | reproduced |
| C4 | `agents_in_range(loc, -1.0)` returns agents, as the distance is squared | reproduced |
| C5 | `step.no_geometry_between((1e9, 1e9))` does not return in useful time | to be checked |
| C6 | Social force, 1100 agents, dt 0.02: `move_on_surface(): path hit a wall` after 436 iterations | reproduced (same error, same iteration) |

## Journal

### 2026-12-13
- Read the September feasibility study, the core, the CGAL-dependent code and the bindings.
- Created this worktree and a detached reference worktree `rust-port-cpp-ref` of the same commit.
- Reference build passes its own suite: 1407 Python tests (70 `slow` ones deselected by default),
  74 `floorfield` tests, and the GTest suite. This is the bar for the Rust build.
- Harness done (`scripts/rust_port/`, sonnet, 32 min, 321k tokens): 53 scenarios, each in its own
  process so that the id counters agree. The agent recorded the C++ build twice with identical
  results. Checked independently: 36 scenarios (models, steering, queries) recorded again and
  compared, all identical.
- Reference recording: `../rust-port-golden/cpp.npz`, not in the repository.
