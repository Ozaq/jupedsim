# Check of the API exploration for 2.0

The report is [`agent-reports/21-exploration-api-2.0.md`](agent-reports/21-exploration-api-2.0.md).
Rerun on 2026-12-14 against 5b9baab60 (release build, macOS arm64, Python 3.14).

## Claims rerun

| Claim | Result |
|---|---|
| Agent ids continue across simulations in one process | Confirmed: two runs of the same script give ids 1, 2, 3 and 4, 5, 6 |
| A refused `add_agent` uses up an id | Confirmed: after 3 refusals the next id is 4 higher |
| `agent.state.desired_speed = -1` is accepted and fails later | Confirmed: `SimulationError: move_on_surface(): path hit a wall` at iteration 199 |
| `agent.state.radius = nan` is accepted | Confirmed |
| `dt` of 0, -1 or NaN is accepted | Confirmed (PedestrianDynamics/jupedsim#1802 is open) |
| States: no `==`, no `repr`, not picklable | Confirmed |
| Model parameters cannot be read; a model cannot be reused | Confirmed (`AttributeError`; `ValueError` "consumed") |
| `sim.agent(ids[0])` with an id from `agent_locations()` fails | Confirmed: `InvalidTypeError`, `uint64` |
| Errors outside `SimulationError` | Confirmed: `ValueError` (model reuse), `TypeError` (`worker_count=-1`), `TrajectoryWriter.Error`, `Hdf5TrajectoryLoader.Error` |
| `Simulation(trajectory_writer=42)` is accepted | Confirmed |
| `notebook_utils` says "Do not use the code here" | Confirmed; 12 files in the tree use it (the report counts 64 uses) |

## Prototypes rerun

- All five patches apply to 5b9baab60 (`git apply --check`).
- The combined build: 1,506 Python tests pass, 5 skipped, 70 slow ones not run.
- Golden scenarios, combined build against 5b9baab60: 50 of 53 identical bit for bit. The 3 that
  differ: `query.errors.models` and `query.errors.simulation` (other error types, on purpose)
  and `query.travel_times` (agent and iteration count readable after `close()`, on purpose).
- Before/after scripts: `p2_bottleneck` gives the same table; `p7_analysis` the same event
  numbers; `p5_rl` the same episode, reset by fork 0.023 ms against 1.3 ms by rebuild.

## Since then

PedestrianDynamics/jupedsim#1800 (merged 2026-12-14) removes `jupedsim_vis`, renames
`trame_viewer` to `jupedsim_viewer` and removes the boundary index API. This branch does not have
it yet.
