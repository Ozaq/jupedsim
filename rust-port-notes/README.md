# Notes of the Rust port

Everything written during the port that is not code. The design is
[`../RUST-PORT-DESIGN.md`](../RUST-PORT-DESIGN.md), the decisions, deviations, findings and
journal are in [`../RUST-PORT-LOG.md`](../RUST-PORT-LOG.md).

| File | What it is |
|---|---|
| [`audit-2026-12-14.md`](audit-2026-12-14.md) | Audit of the whole branch: bugs, risks, load, missing tests, what to delete. Mostly the Python layers, which the port did not change. |
| [`api-2.0.md`](api-2.0.md) | Check of the API exploration ([`agent-reports/21-exploration-api-2.0.md`](agent-reports/21-exploration-api-2.0.md)): which claims and prototypes were rerun, with what result. |
| [`see-through-walls.md`](see-through-walls.md) | Analysis of the "agents see through walls" bug (C++ and port alike), the text of PedestrianDynamics/jupedsim#1805. |
| [`agent-reports/`](agent-reports) | Final report of every subagent, unedited, in the order they ran, each with its brief: the port itself (01-08), three reviews (09, 11, 19-20), two explorations (10, 21) and the improvements after the port (12-18). Paths in them point to worktrees and scratch directories that no longer exist. |
| [`prototypes/rust/`](prototypes/rust) | Patches of the Rust exploration (10), against the branch as it was then. |
| [`prototypes/api-2.0/`](prototypes/api-2.0) | The four API prototypes of the 2.0 exploration (21), each `git apply`-able to 5b9baab60, and the before/after example scripts. |

The reports are model output: claims marked "ran" were executed by the agent, the reviews'
findings were checked before they were fixed (see the log), and the API report's main claims
were rerun (see `api-2.0.md`).
