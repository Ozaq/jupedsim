<!-- SPDX-License-Identifier: LGPL-3.0-or-later -->

# Simulation

This page will explain how a simulation is set up and how it runs, from one iteration to the next.

## Use several processor cores

### One large simulation

`worker_count` lets threads help the one that calls `iterate()`:

```python
simulation = jps.Simulation(model=model, geometry=geometry, worker_count=4)
```

The results are the same for every number of workers, to the last bit. Only the time differs: the threads
share the work of the pedestrian model, which is the largest part of an iteration. All else, such as routing
and writing trajectories, is done by one thread.

- **100 agents or more:** worth it. Start with 3 or 4 workers and compare
  [the timings](../debugging/profiling_and_timing.rst). More workers than the processor has fast cores rarely
  help.
- **Fewer than about 30 agents:** there is too little to share, and the workers are not used. Nothing is lost
  either.
- **Models written in Python:** are always called by the thread of `iterate()`, one agent after the other.
  Workers do not help.

### Many simulations

Run a parameter sweep in several processes, e.g. with {py:mod}`multiprocessing` or
{py:class}`concurrent.futures.ProcessPoolExecutor`, one per core, and leave `worker_count` at 0. The cores are
busy already; workers would only compete for them.

Simulations can also run in several {py:mod}`threads <threading>` of one process. This is worth it if an
iteration takes a few hundred microseconds or more. Only one thread at a time can run Python code, so your own
code between the iterations, and models written in Python, do not get faster.

Use a simulation from one thread at a time. If several use it, they take turns, and
{py:meth}`~jupedsim.Simulation.reached_targets` and {py:meth}`~jupedsim.Simulation.removed_agents` are only
useful for the one that iterates.

```{note}
A thread that computes in Python without a break slows down simulations in other threads: after each
iteration, they wait up to 5 ms until the interpreter lets them go on. {py:func}`sys.setswitchinterval` makes
this shorter. Processes do not have this problem.
```
