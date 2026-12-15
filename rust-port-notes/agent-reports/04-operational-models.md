# Operational models

Final report of a subagent of the port, unedited. Its brief follows the report.

All seven operational models are ported to Rust and bit-identical to the C++ in every comparison I ran. Work is committed on `rust-port-models` (3 commits, not pushed, tree clean).

**One crash is still open and needs a fix in the geometry port:** `radius = inf` segfaults in the Rust too (details under C++ findings).

**Commits**
- `bf265662a`: cheaper neighbour and wall queries (shared contracts)
- `28afa80ce`: the seven models
- `465a344f6`: the comparison against recorded C++ behaviour. It adds:
  - generator `scripts/rust_port/model_vectors.{cpp,sh}`
  - test `libsimulator/tests/model_vectors.rs`
  - fixture `libsimulator/tests/data/model_vectors.txt` (970 kB)

The test is `#[ignore = "needs the geometry"]`. `JPS_MODEL_VECTORS=<file>` compares another recording. The four GTest suites were already ported by the foundation; I only corrected ignore texts and adapted one call.

**Shared contract changes**
- `WarpDriverModel::new` returns `Result<Self>`, because the C++ constructor throws for sigma <= 0.
- `NeighborView.state` is now `NeighborState` (`Stored(&State)` or `Mapped(Box<State>)`, derefs to the state) instead of `Cow`, and its location is a reference. The struct shrinks from 192 to 40 bytes. The box is one allocation per neighbour that the C++ does not have, but only with a `NeighborStateMapper`.
- `AgentView::walls_ahead` returns an inline `WallsAhead` (at most 3 walls, derefs to a slice) instead of a `Vec`.
- New `NeighborhoodSearch::try_for_each_in_range` and `EnvironmentQuery::try_for_each_agent_in_range`, same order as the iterators. A unit test checks the order.

**Tests on the branch**
- `cargo test --workspace`: 186 passed, 0 failed, 36 ignored (35 unit tests plus `model_vectors`, all waiting for geometry).
- fmt and clippy `-D warnings` are clean.

**Differential results (randomised parameters, states and crowds, also in bad states; all bits equal, NaNs treated as equal)**

| Run | Result |
|---|---|
| Stand-in geometry: the C++ logged 9.2 million geometry queries with answers; the Rust had to ask the same ones in the same order with the same arguments | 465,988 results identical, about 52,000 to 67,000 steps per model |
| Real geometry: scratch copy of `rust-port-geometry`'s uncommitted state plus my changes | 309,790 results and the fixture identical; all 163 unit tests pass, including the ignored ones |

- A result is an agent step, a constraint check with its full message text, or an error.
- The stand-in exists only in the scratchpad.
- Reversing the neighbour order on purpose made the test fail, so it is sensitive to order.
- The real-geometry run used a moving target and needs repeating after the merge. There I left out `test_segment_grid.rs`, which did not compile at that moment.

**Not covered by the differential**
- several regions, stairs or storeys
- neighbours seen through a state mapper
- text of log messages
- infinite radius
- C++ lines a 60-part coverage run never reached, all in warp driver: the sigma error, the wrong-state-type constraint error, the negative `velocityUncertaintyY` error, and the final speed cap (line 749). I ported these by reading only.

**Performance (400 agents, open space, geometry queries stubbed in both)**

| Model | Rust slower than C++ by |
|---|---|
| social force, CFS, Tordeux, motivation, anticipation | 12 to 18 % |
| GCFM | 9 % |
| warp driver | 2 % |

Before the query changes, all but warp driver were about 50 % slower or more.

**C++ findings (reproduced, not fixed)**
1. **`radius = inf` segfault:**
   - Social force and warp driver have no upper bound on the radius, so `check_model_constraint` calls `walls_in_range(inf)`.
   - That reaches `PortalBoundaryIndex::query`, then `process_window_job`, where CGAL's exact `Surface_sweep_2` dereferences null.
   - 1e300 and 1e308 are fine and give the normal "too close to geometry boundaries" error. The other models reject infinity first.
   - The Rust models pass it on the same way, and with the in-progress geometry the Rust also exits with SIGSEGV.
   - I suggest rejecting non-finite distances in `line_segments_in_range` or in the cgal-glue call.
2. **`radius = NaN` is accepted** by both models, in C++ and Rust, because every comparison is false.
3. **GCFM can produce a NaN movement.** The next step then fails with "ClearanceField: point (nan, nan) is outside the bounding box of region 0". It happens mostly with overlapping agents I inserted without the constraint check. It also occurred before I added those, but I did not trace the cause. Social force did it once.
4. **A neighbour of another model** throws `std::bad_variant_access`; the Rust returns `Error::WrongStateType`.

**Known deviation:** if warp driver steps with a negative `num_samples` (only possible when the constraint check is skipped), the C++ throws `std::length_error` and the Rust returns `Error::InvalidValue`.

**Open points**
- After the geometry merge, remove the `ignore` attributes and rerun with a larger recording, e.g. `model_vectors.sh <build> <out> 100 40 25`.
- Guard against infinite distances in the geometry port.
- `rust-port-geometry` still has the model skeletons and the old `agent_view.rs`. None of its current source changes touch the files I changed.

---

## Brief

You port the seven built-in operational models of JuPedSim from C++ to Rust, faithfully and bit-identically. Work only in /Users/kkratz/workspaces/jps/worktrees/rust-port-models (branch rust-port-models). FIRST read RUST-PORT-DESIGN.md (binding, esp. Floating point) and RUST-PORT-LOG.md there. The foundation exists: primitives, agent_view.rs, model states, skeletons of the models in libsimulator/src/operational_models/*. Untouched C++ reference: ../rust-port-cpp-ref (read only), its build ../rust-port-cpp-ref-build (libsimulator.a, compile_commands.json).

Port: social force, generalized centrifugal force, collision free speed, collision free speed Tordeux2016, motivation collision free speed, anticipation velocity, warp driver; plus the GTest suites concerning models (test_custom_model, test_agent_rng, test_agent_view, test_operational_decision_system parts) as far as still open. Same constraint checks with identical message texts, same evaluation order of neighbours, random draws and floating point operations. Pay attention to: std::min/max/clamp semantics, short-circuit order when it draws random numbers or calls something that can fail, integer/float conversions, float vs double literals, pow vs multiplication, accumulate start values, boost distributions, std::sort/min_element/max_element ties. Reading a neighbour state of another model returns Error::WrongStateType.

Geometry is being ported in parallel in another worktree, so geometry functions are still todo!(). Differential check, mandatory: use a test-only stand-in. E.g. build the C++ side against the reference libsimulator.a with a simple large flat region plus some obstacles; on the Rust side, test the models where `clearance` / walls come from recorded C++ answers, or with a small trait/hook under cfg(test) kept out of the production code. If that gets ugly, compare each model's internal functions (made visible via a small C++ program that includes the .cpp) on many random inputs instead and cover walls-free steps end to end; say clearly what is not covered, the golden trajectories will cover it later. Throwaway programs go to /private/tmp/claude-501/s/106087972728/scratchpad/models. Commit a compact fixture (<1 MB) as regression test if sensible.

Performance matters: these are the hot loops. No allocations the C++ does not have; note that NeighborView.state is a Cow.

Rules: no behaviour changes; C++ bugs are reproduced and reported. SPDX headers, idiomatic Rust, clippy (-D warnings) and fmt clean, no `unsafe`. Only edit operational_models and your tests; if a shared contract must change, keep it minimal and report it. Don't delete C++ sources. The machine has 8 cores shared with two other agents. Commits: `source /Users/kkratz/workspaces/jps/worktrees/rust-port-build/.venv/bin/activate` first (pre-commit hook, never --no-verify), concise subjects, final line `<attribution line>`; never push. Don't edit RUST-PORT-LOG.md.

Also find out why add_agent with radius=inf segfaults in the C++ for social force and warp driver (reported finding), and what the Rust does.

Final report, concise: what exists, contract changes, observed test counts, differential results incl. what they do not cover, C++ findings, open points.
