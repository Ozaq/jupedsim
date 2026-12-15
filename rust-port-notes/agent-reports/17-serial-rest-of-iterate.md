# Serial rest of iterate

Final report of a subagent of the port, unedited. Its brief follows the report.

The serial rest is faster on one thread, and worker threads now also help with the tactical step. A whole iteration of 1000 agents (light model, 4 workers) is 2.7 times as fast as without workers, before 2.3. With 20000 agents it is 3.5, before 2.3. Results are unchanged, bit for bit. There are 8 commits on `rust-serial`, not pushed, and the worktree is clean.

The machine was never quiet: M1 with 4 fast and 4 slow cores, load 3 to 7, two cores busy with other processes. Before and after ran interleaved and I took the best of several runs, except the solving and steering tables, which are best of several, one version after the other. Read the 8-worker column with care.

## Profile before any change
One thread, collision free speed model, one region, µs per iteration:

| agents | total | operational step (1) | tactical | grid, first of 2 updates | strategical |
|---|---|---|---|---|---|
| 100 | 154 | 141 | 10 | 1 | 1 |
| 1000 | 980 | 840 | 109 | 16 | 12 |
| 5000 | 4209 | 3467 | 561 | 112 | 67 |
| 20000 | 16628 | 13320 | 2335 | 533 | 412 |

(1) Includes copying the agents and the second grid update.

- **Four regions:** like one.
- **16 targets, 20000 agents:** the tactical step takes 5.8 of 23.8 ms, because more floor fields no longer fit the cache.
- **Named agents:** 1 to 2 % more time.
- **Warp driver:** only 1 to 2 % lies outside the operational step.
- **Steered agents:** the tactical step takes about 70 %, 1.8 µs per agent in CGAL.
- **Steering to two or more locations:** only the last shortest path tree was kept, so trees were rebuilt for nearly every agent in every step. 100 agents took 3.8 ms instead of 0.3 ms per iteration.

## Changes
Lines are added/removed, including tests and docs.

| Commit | Gain | Lines |
|---|---|---|
| `9182e364d` Solver sweeps only rows that can still change | solving takes 0.4 to 0.6 of the time, one thread | +72/−25 |
| `5c97940ca` Grid sorts only agents that changed their cell | update 4 to 6 instead of 20 to 30 ns per agent, twice per iteration; never slower, even if most move | +89/−16 |
| `a8622722b` Floor field queries take `&self` (`OnceLock`) | needed for the next one; a lookup is 8 % faster | +80/−57 |
| `f4603eb77` Workers solve floor fields and look up directions | see tables; dividing work moved to `Workers::try_for_each`, also used by the operational step | +296/−152 |
| `6389a38e4` Each agent is copied right before it is stepped | 10 % of an iteration with 4 workers | +11/−6 |
| `68e7c1fa8` Trees of all steering locations are kept | 13 to 15 times as fast with several locations; unused trees are dropped each iteration, at most about 300 MB | +86/−30 |
| `bd8151006` Tactical step without workers is a plain loop again | undoes a loss of 15 ns per agent from `f4603eb77` | +12/−9 |
| `1fa7bb14b` User guide and floor field `DESIGN.md` | – | +8/−8 |

`RUST-PORT-DESIGN.md` is updated in the commits it belongs to.

## Whole iterations
µs, before → after. In brackets: speed-up against the same version without workers, before → after.

**Collision free speed model**

| agents | 0 | 1 | 2 | 4 | 8 |
|---|---|---|---|---|---|
| 100 | 147 → 148 | 103 → 104 (1.4 → 1.4) | 89 → 89 (1.6 → 1.7) | 94 → 92 (1.6 → 1.6) | 93 → 91 (1.6 → 1.6) |
| 1000 | 932 → 896 | 580 → 501 (1.6 → 1.8) | 466 → 376 (2.0 → 2.4) | 408 → 330 (2.3 → 2.7) | 420 → 325 (2.2 → 2.8) |
| 5000 | 3935 → 3738 | 2437 → 2015 (1.6 → 1.9) | 1982 → 1467 (2.0 → 2.5) | 1673 → 1117 (2.4 → 3.3) | 1592 → 1029 (2.5 → 3.6) |
| 20000 | 15327 → 14349 | 9681 → 7741 (1.6 → 1.9) | 7796 → 5543 (2.0 → 2.6) | 6613 → 4125 (2.3 → 3.5) | 6121 → 3607 (2.5 → 4.0) |

**Warp driver** (few rounds; 0 to 6 % gain, within noise; not measured with 20000 agents)

| agents | 0 | 1 | 2 | 4 | 8 |
|---|---|---|---|---|---|
| 100 | 857 → 850 | 487 → 471 | 367 → 358 | 299 → 284 | 272 → 266 |
| 1000 | 9876 → 9750 | 5266 → 5336 | 3732 → 3620 | 2678 → 2607 | 2238 → 2287 |
| 5000 | 49330 → 49420 | 25950 → 26080 | 18825 → 18601 | 13949 → 13137 | 10879 → 10636 |

- **16 targets, 20000 agents:** 22.0 → 20.1 ms alone, 11.0 → 5.9 ms with 4 workers, 10.3 → 5.1 ms with 8.
- **Without workers, in cycles:** 1 % more for 100 light agents (2 % fewer instructions; I found no cause and take it for code layout), 1 to 6 % fewer in all other cases.
- **Shares after, 5000 agents, 4 workers, 1115 µs:** operational 844, tactical 185, strategical 59, grid 21 (the first update).

**Solving 16 targets** (the iteration after a speed field changed), ms:

| | before (any number of workers) | after, 0 | 4 | 8 |
|---|---|---|---|---|
| hall 20 m, 4 pillars | 7.6 | 4.3 | 1.2 | 1.0 |
| 60 m, way turns 9 times | 115 | 45 | 12 | 10 |
| 4 floors of 60 m | 197 | 115 | 30 | 22 |
| hall 200 m, 100 pillars | 1200 | 697 | 192 | 137 |

**Steered agents, no workers**, ms per iteration:

| agents, locations | before | after |
|---|---|---|
| 100, 1 | 0.31 | 0.31 |
| 100, 100 | 4.1 | 0.31 |
| 1000, 1000 | 39.4 | 2.6 |

## Checks
- `cargo fmt --check` and clippy `-D warnings` are clean.
- `cargo test`, release and checked profile: 577 passed, 1 ignored, each. That is 573 plus 4 new tests.
- Python: 1510 passed, 2 skipped.
- Golden scenarios with 0, 4 and 8 workers: 471 arrays and 53 logs, 0 differ, each.
- 1000 new random simulations (800000 to 800999): 444165 results identical. The C++ did not hang this time.
- My own comparison: 7 crowds of 300 to 1500 agents with speed fields changing on the way, several targets, regions, steering and 4 models. Positions, directions, reached targets and removals are identical to the old version with 0, 1, 3 and 8 workers.
- Pre-commit hooks ran on every commit. No new `unsafe`, no new dependencies.

## Left, and why
- **Cheap-to-clone names:** reusing the memory of the names saves 3 % of the instructions but no measurable cycles.
- **Parallel `record_reached` and grid update:** would save an estimated 3 to 4 % for 5000 agents or more with 4 workers, and nothing for 1000.
- **Steered agents on workers:** CGAL's trees are not `Sync`. About 80 % of that time is two searches on the surface. Moving the second one into `Surface` in the glue could make crowds of 1000 steered agents about twice as fast (estimated). It would also widen what the existing `unsafe impl Sync` promises.
- **First solve when agents are added:** `add_agent` returns an agent with its direction, so a target is still solved there, one at a time. It only gets the one-thread gain. Solving a whole route ahead would waste work if a speed field is set afterwards.
- **Regions of one target in parallel:** each solve depends on the one before, so I did not try it.
- **Threshold of 30 µs per worker:** other values and a square root rule made no difference beyond noise.

## Behaviour to know
- The states a Python model returned two steps ago are now released agent by agent between its calls, no longer all before the first call. This only shows if a state has a `__del__`.
- A floor field that cannot be solved is remembered until a speed field changes. The error is the same.

---

## Brief

Make the serial rest of `Simulation::iterate` in the Rust core of JuPedSim (pedestrian simulator, ported from C++) faster, first on one thread, then by dividing it among the existing worker threads where measurements justify it. Work in the git worktree /Users/kkratz/workspaces/jps/worktrees/rust-serial (branch rust-serial, own copy of the CGAL submodule). Another agent prepares a thread sanitizer job for CI in a sibling worktree; it does not touch the sources.

Read RUST-PORT-DESIGN.md, RUST-PORT-LOG.md (from "After the port: improvements" on), CONTRIBUTING.md, then libsimulator/src/{simulation,workers,agent_generations,tactical_decision_system,strategical_desicion_system,neighborhood_search,routing_engine,floorfield_routing_engine}.rs and libfloorfield/src/multi_region.rs. `Workers::work_together` is how work is divided; `compute_next_with` in agent_generations.rs decides adaptively whether helpers are worth waking (30 us of work each).

Why: with worker_count the operational step of 1000 agents with a light model is 2.8 times as fast, the whole iteration only 2.2 times.

Tasks
1. Profile where a whole iteration spends its time outside of the operational step, for 100, 1000, 5000 and 20000 agents, light model (collision free speed) and warp driver, one and several regions, several targets, named agents, steered agents. Tools: `sample`, `/usr/bin/time -l` (instructions and cycles are robust against load), /private/tmp/claude-501/s/106087972728/scratchpad/perf/{whole.py,wholecnt.sh,top2.py}. Say what you find before you change something.
2. Improve what costs, single-threaded first: e.g. sorting the neighborhood grid anew every step although agents hardly move, copying all agents into the next generation (names are `String`s: cheap-to-clone names?), looking up floor field directions, the records of reached targets.
3. Parallel tactical step: solve all destinations that are needed first, then look up directions read-only (`&self`), so agents can be divided like in the operational step. Solving of several destinations, or of the regions of one, in parallel, if the code allows it without getting complicated: a simulation with many targets on a large floor spends seconds there at the first iteration and after each change of a speed field. Measure before and after.
4. Other serial parts likewise, if they matter after 2 and 3.
Stop where the gain no longer justifies the code. A finding "not worth it, because ..." with numbers is a good result.

Binding rules
- Results bit-identical to the C++ and independent of worker_count, including the order of errors, messages, records, ids and events. With worker_count=0 nothing gets slower; small crowds do not get slower with workers.
- Existing Python API and tests unchanged; tests not weakened. No new `unsafe`, no new dependencies.
- Keep the code simple: readers know C++ and Python better than Rust. Clippy lints of the workspace apply (no unwrap/expect/panic in the core). Comments only where they explain a why, plain short English, no history.
- Commit in sensible steps, hooks active (`source ../rust-port-build/.venv/bin/activate` puts pre-commit on the PATH; do not install anything into that venv), never --no-verify. Last line of each message: `<attribution line>`. Do not push, do not touch other worktrees or branches, do not use git stash. Do not edit RUST-PORT-LOG.md or CLAUDE.md; update RUST-PORT-DESIGN.md where it becomes false.
- Your own venv and builds in /private/tmp/claude-501/s/106087972728/scratchpad/p3 (uv, Python 3.14; packages: maturin>=1.16,<2 numpy~=2.2 shapely~=2.0 h5py~=3.11 hdf5plugin~=7.0 pytest~=9.1 pandas~=2.2 pedpy~=1.5 scipy~=1.18 joblib~=1.6 nbclient~=0.11 nbformat~=5.11 ipykernel~=7.4 mypy~=2.3 types-shapely~=2.1 plotly>=6 sphinx~=8.1 myst-nb~=1.1).

Verify, and report real output: cargo fmt --check; clippy -D warnings; cargo test --release --workspace and --profile checked (573 pass before, 1 ignored); Python tests (1510 pass, 2 skipped) as `PYTHONPATH=python_modules/jupedsim_examples python -m pytest -q python_modules/jupedsim/tests python_modules/jupedsim_examples/tests`; golden scenarios with 0, 4 and 8 workers (`python scripts/rust_port/golden.py record --worker-count N --out X.npz`, `python scripts/rust_port/check_parity.py ../rust-port-golden/cpp.npz X.npz`: 0 differ); 1000 new random simulations against the C++ build (`scripts/rust_port/simulation_vectors.sh ../rust-port-cpp-ref-build FILE 800000 1000 30 80 40`, then `JPS_SIMULATION_VECTORS=FILE cargo test --release -p simulator --test simulation_vectors -- --nocapture`; the C++ hangs in about one of 1000: go on after that scenario, kill only processes you started).

Report concisely: profile before and after, each change with its gain and cost in lines, speed-up of whole iterations by agents (100, 1000, 5000, 20000) and workers (0, 1, 2, 4, 8) before and after, time to solve many targets before and after, checks, what you left and why.
