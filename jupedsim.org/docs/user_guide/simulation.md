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
share the work of the pedestrian model, which is the largest part of an iteration, and that of finding the way
to the targets. All else, such as steering agents to a location and writing trajectories, is done by one thread.

- **100 agents or more:** worth it. Start with 3 or 4 workers and compare
  [the timings](../debugging/profiling_and_timing.rst). More workers than the processor has fast cores rarely
  help.
- **Fewer than about 30 agents:** there is usually too little to share, and the workers are not used. Nothing is lost
  either.
- **Models written in Python:** are always called by the thread of `iterate()`, one agent after the other.
  Workers only help to find the way to the targets.

The threads are shared by all simulations with the same `worker_count`, so it costs nothing to have many of
them. They help one simulation at a time. If several iterate at once, in threads of your own, the others do
without: none waits for another one.

### Many simulations

Run a parameter sweep in several processes, e.g. with {py:mod}`multiprocessing` or
{py:class}`concurrent.futures.ProcessPoolExecutor`, one per core, and leave `worker_count` at 0. The cores are
busy already; workers would only compete for them.

Simulations can also run in several {py:mod}`threads <threading>` of one process. Only one thread at a time can
run Python code, so your own code between the iterations, and models written in Python, do not get faster.

### One simulation, several threads

Use a simulation from one thread at a time if you can. If several use it, they take turns: whoever comes while an
iteration runs waits for its end. {py:meth}`~jupedsim.Simulation.reached_targets` and
{py:meth}`~jupedsim.Simulation.removed_agents` are only useful for the thread that iterates, as its next
`iterate()` replaces them.

While the simulation runs Python code of yours, the other threads do not wait. Such code is a model written in
Python, also while `fork()` copies it, and a callback for log messages. It may itself wait for another thread, so
waiting for its end could last forever. Meanwhile, other threads can read from the simulation, except travel times.
What would change it, as well as `iterate()` and `fork()`, raises a {py:class}`~jupedsim.SimulationError`:

```
fork is not allowed while iterate is running
```

So with a model written in Python, let only one thread change, iterate and fork the simulation, or let all of them
hold a {py:class}`threading.Lock` of your own for these calls.

### Copies of the process

{py:func}`os.fork` copies only the thread that calls it, and so does {py:mod}`multiprocessing` with the start
method `fork`. If another thread was iterating a simulation at that moment, this simulation stays in the middle of
the iteration in the new process and cannot be used there: calls raise `... is not allowed while iterate is
running`. All others can be used, with workers of their own. Create the simulation in the new process, or start the
process while nobody iterates.
